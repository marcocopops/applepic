"""Arm planner that empties the crate from an uncertain picture of it (night task T2), used by ../scripts/check_unload.py.

Unlike crate_arm.py, which takes the first grasp that fits, it tries many and keeps the one with the most room around the fingers: the
places it gets are wrong by up to a centimetre or so. Reads one JSON request per line on stdin, answers with one JSON line on stdout:
  {"apples": [[x, y, z, diameter], ...], "avoid": [...], "to": [[x, y, z], ...], "start": q, "folded": q, "seed": n, "deep": [m, ...]}
  -> {"index", "room", "go", "down", "up", "carry", "home"}: joint paths, or null when no apple can be taken. Robot frame, metres, radians.
With "ground": [[x, y], ...] instead of "to", and "laid": [[x, y, z, diameter], ...] the apples already on the ground, the apple is put down on one of these places, the first
that works: `carry` ends above it, and the answer also has "spot" (its number), "lower" (the apple just above the ground), "open" and "away" (straight up, jaw open).
"""

import json
from multiprocessing import Pool, Value
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parents[1]))

import warp as wp  # noqa: E402

from crate_arm import free, jaw, path, PUSH, raised, SIZES  # noqa: E402
import robot_layout  # noqa: E402
from applepic_learning import layout, prototype, reach, so101  # noqa: E402

WORKERS = 4
GAPS = {0.060: 0.012, 0.075: 0.010, 0.090: 0.007}      # m, between the fixed finger and the apple before the jaw closes: its place is not exact
DEEP = 0.004          # m, fingertips lower than for an apple whose place is known
LIFTS = (0.09, 0.07, 0.055, 0.04)     # m, up with the apple before it leaves its neighbours: the arm is low, 5 cm is often all it can do
LEAN, FAR_LEAN = np.radians(20), np.radians(35)      # of the gripper around an apple, and around one that is out of reach otherwise
STACKED = 0.035                        # m, under an apple that lies on others
UPRIGHT = 0.03                         # m per rad: see `raised`
MARGIN = {'margin': 0.004}             # m, around the arm on its way
HELD = [{'margin': 0.004, 'held_margin': m} for m in (0.012, 0.008, 0.004)]      # the apple is not exactly where it should be between the fingers
TOUCH = 0.004                          # m, an apple that lies against a wall may rub it on its way up: refused without this, it stayed in the crate (D49)
ENOUGH = 0.007                         # m, more room than this is not worth looking for
OPENINGS = {0.060: (50, 58, 66), 0.075: (58, 68, 80), 0.090: (72, 80, 88)}      # deg
FINGERS = ('gripper', 'moving_jaw_so101_v1')
LEANS = (30, 40, 50)                   # deg, the gripper never leans more with an apple in it: tried in this order. The apple hangs between two points and
#                                        rolls out of the fingers when they turn over
GROUND_GAP, ABOVE, RELEASE = 0.012, 0.10, 18      # m, m, deg: under an apple that is let go, height of the way down, how much the jaw opens: its neighbours are near
CLEAR = 0.235                          # m, under the apple while it passes over the front wall
POSES, GOALS = {}, {}
HIGH = {}                              # joint angles, height of the apple [m] and lean [deg] of poses that hold an apple high
DONE = Value('l', -1)    # number of the last request whose path is found: the other processes stop looking


class Upright(layout.Cell):
    """The arm on the robot; a pose that leans the gripper more than `lean` degrees with an apple in it counts as a collision."""

    lean = LEANS[0]

    def __init__(self, held=None):
        """`held`: diameter of the apple to hold, the size class of the poses if it is not given."""
        super().__init__(robot_layout.STUDY, robot_layout.CHOSEN)
        self.held = held

    def collides(self, q, diameter, apples=(), holding=True, **margins):
        if not holding:
            return super().collides(q, diameter, apples, holding=False, **margins)
        hit = self.arm.forward(q)[1][:, 5, 2, 2] < np.cos(np.radians(self.lean))
        if not hit.all():
            hit[~hit] = super().collides(q[~hit], self.held or diameter, apples, holding=True, **margins)
        return hit


def size_class(diameter):
    return min(SIZES, key=lambda s: abs(s - diameter))


def room(cell, q, target, others):
    """Smallest distance [m] from the fingers to the apple they go around, to the others (which may be pushed a little), to the boards."""
    links, _, _ = cell.links(q)
    points = np.concatenate([cell.world(links[f]) for f in FINGERS], axis=1)
    best = (np.linalg.norm(points - target[:3], axis=-1) - target[3] / 2).min(1)          # below 0: the finger lands on the apple
    for a in others:
        best = np.minimum(best, (np.linalg.norm(points - a[:3], axis=-1) - a[3] / 2).min(1) + PUSH)
    for local, boxes in cell._frames(points):
        for low, high in boxes:
            outside = np.linalg.norm(np.maximum(np.maximum(low - local, local - high), 0), axis=-1)
            best = np.minimum(best, outside.min(1))
    return best


def aims(cell, centre, size, count):
    """Joint angles (n, 6) that put the middle of the grip at `centre`, any turn and little lean: grid poses, then a few steps of
    a solver, which keeps the lean and the turn it starts from."""
    rng, arm, poses = cell.rng, cell.arm, POSES[size]
    offset = cell.turn[:2, :2].T @ (np.asarray(centre[:2]) - cell.pan)
    radius, bearing = np.hypot(*offset), np.arctan2(offset[1], offset[0])
    for reach_more, lean in ((0.02, LEAN), (0.06, FAR_LEAN)):
        first, last = np.searchsorted(poses.radius, [radius - reach_more, radius + reach_more])
        near = first + np.flatnonzero(np.abs(poses.height[first:last] - (centre[2] - cell.z)) < 0.02)
        if near.size:
            break
    else:
        return np.zeros((0, 6))
    near = rng.choice(near, count)
    q = poses.q[near].copy()
    q[:, 0] = cell.pan_sign * ((bearing - poses.bearing[near] + np.pi) % (2 * np.pi) - np.pi)
    q[:, 4] += rng.uniform(-0.3, 0.3, count)
    q[:, 5] = np.radians(rng.choice(OPENINGS[size], count))
    grip, lower, upper = reach.grip_point(size + 2 * GAPS[size]), arm.lower + 0.03, arm.upper - 0.03
    probes = np.vstack([np.zeros(6), 1e-4 * np.eye(6)[:4]])
    for _ in range(8):
        position, rotation = arm.forward(q[:, None] + probes)
        places = cell.world(position[..., 5, :] + rotation[..., 5, :, :] @ grip)
        error = centre - places[:, 0]
        jacobian = np.swapaxes(places[:, 1:] - places[:, :1], 1, 2) / 1e-4
        square = jacobian @ np.swapaxes(jacobian, 1, 2) + 1e-5 * np.eye(3)
        q[:, :4] += np.clip((np.swapaxes(jacobian, 1, 2) @ np.linalg.solve(square, error[..., None]))[..., 0], -0.3, 0.3)
        q[:, :5] = np.clip(q[:, :5], lower[:5], upper[:5])
    position, rotation = arm.forward(q)
    off = np.linalg.norm(cell.world(position[:, 5] + rotation[:, 5] @ grip) - centre, axis=1)
    return q[(off < 0.0015) & (rotation[:, 5, 2, 2] > np.cos(lean))]


def inside(cell, apple):
    """The apple moved out of the boards it cannot be in: its place is only known to a centimetre or so."""
    centre, radius = np.array(apple[:3], float), apple[3] / 2
    origin, turn, boards = cell.tray
    guides = [(origin + turn @ middle, turn @ rotation, -half, half) for middle, rotation, half in cell.guides]
    for _ in range(5):
        for start, axes, low, high in [*((origin, turn, *b) for b in boards), *guides]:
            local = (centre - start) @ axes
            gap = local - np.clip(local, low, high)
            distance = np.linalg.norm(gap)
            if 0 < distance < radius:
                centre = centre + axes @ gap * (radius / distance - 1)
    return [*centre.tolist(), apple[3]]


def search(job):
    """The grasp of one apple with the most room that was found in `seconds`: (room, index, above, at, margins on the way), or None."""
    apples, avoid, index, seed, seconds, deep = job
    cell = Upright(apples[index][3])
    cell.rng = rng = np.random.default_rng([seed, index])
    target = np.array(apples[index])
    others = [np.array(a) for k, a in enumerate(apples) if k != index] + [np.array(a) for a in avoid]
    loose = [np.array([*a[:3], a[3] - 2 * PUSH]) for a in others]
    size, end, best = size_class(target[3]), time.monotonic() + seconds, None
    while time.monotonic() < end and (best is None or best[0] < ENOUGH):
        cell.sunk = rng.choice(deep)
        q = aims(cell, target[:3] - (0, 0, cell.sunk), size, 96)
        if not len(q):
            continue
        q = q[~cell.collides(q, size, loose, holding=False)]
        if not len(q):
            continue
        scores = np.minimum(room(cell, q, target, others), ENOUGH)
        for k in np.argsort(-scores)[:8]:
            if scores[k] < 0 or best is not None and scores[k] <= best[0] or time.monotonic() > end:
                break
            for lift in LIFTS:
                above = raised(cell, q[k], size, (*rng.uniform(-0.02, 0.02, 2), lift), UPRIGHT)
                if above is None:
                    continue
                line = above + np.linspace(0, 1, 7)[:, None] * (q[k] - above)
                score = min(scores[k], room(cell, line, target, others).min())
                if score < 0 or best is not None and score <= best[0]:
                    continue
                held, held_above = q[k].copy(), above.copy()
                cell.lean = LEANS[-1]
                held[5] = held_above[5] = jaw(size, True)
                margins = next((m for m in HELD if not cell.collides(held_above[None], size, loose, **m)[0]), None)
                if margins and free(cell, held, held_above, size, loose, True, held_margin=-TOUCH) and free(cell, above, q[k], size, loose, False):
                    best = float(score), index, above, q[k], margins, cell.sunk
                    break
    return best


def high_poses(cell, size, count=60000):
    """Poses that hold the apple above the front wall, for `HIGH`."""
    rng, arm = np.random.default_rng(0), cell.arm
    q = rng.uniform(arm.lower + 0.05, arm.upper - 0.05, (count, 6))
    q[:, 5] = jaw(size, True)
    position, rotation = arm.forward(q)
    lean = np.degrees(np.arccos(np.clip(rotation[:, 5, 2, 2], -1, 1)))
    height = cell.world(position[:, 5] + rotation[:, 5] @ reach.grip_point(size))[:, 2]
    good = (lean < LEANS[-1]) & (height - size / 2 > CLEAR)
    return q[good], height[good], lean[good]


def over(cell, start, end, size, others, rng, stop, tries=12, **margins):
    """Way out with the apple: up, over the wall, down. The gripper stays upright, where random trees (`path`) hardly find anything."""
    def clear(a, b):
        return free(cell, a, b, size, others, True, **margins)
    if clear(start, end):
        return [start, end]
    q, _, lean = HIGH[size]
    q = q[lean < cell.lean - 2]
    first = q[rng.choice(len(q), min(len(q), 400), replace=False)].copy()
    # The turn of the gripper is free: between that of the start and that of the end
    first[:, 4] = start[4] + rng.uniform(0, 1, len(first)) * (end[4] - start[4])
    first[:, 0] = start[0] + rng.uniform(-0.1, 0.5, len(first)) * (end[0] - start[0])
    first = first[np.argsort(np.abs(first - start)[:, :5].max(1) + 0.5 * np.abs(first - end)[:, 1:5].max(1))[:80]]
    second = first.copy()
    second[:, 0] = end[0]
    good = ~cell.collides(first, size, others, holding=True, **margins)
    good[good] = ~cell.collides(second[good], size, others, holding=True, **margins)
    for a, b in list(zip(first[good], second[good]))[:tries]:
        if stop():
            return None
        if clear(start, a) and clear(b, end) and clear(a, b):
            line = [start, a, b, end]
            return [start, b, end] if clear(start, b) else [start, a, end] if clear(a, end) else line
    return None


def lay(cell, spot, size, laid, tries=4):
    """Poses (above, at the ground, the same with the jaw open, above with the jaw open) that put an apple down between those already there, or None."""
    hold = np.degrees(jaw(size, True))
    mine = np.array([*spot, size / 2, size - 0.012])           # the fingers may brush the apple they leave
    for k in range(tries):
        centre = [*spot, size / 2 + GROUND_GAP - (cell.sunk if k < tries // 2 else 0)]          # an apple deep in the gripper hangs higher
        low = cell.pose(GOALS[size], centre, hold, laid, 96)
        if low is None:
            continue
        above = raised(cell, low, size, (0, 0, ABOVE), UPRIGHT)
        if above is None or not free(cell, above, low, size, laid, True):
            continue
        opened, away = low.copy(), above.copy()
        opened[5] = away[5] = np.radians(hold + RELEASE)
        if free(cell, low, opened, size, laid, False) and free(cell, opened, away, size, [*laid, mine], False):
            return above, low, opened, away
    return None


def move(job):
    """The rest of the pick and place for one grasp: joint paths, or None."""
    request, grasp, seed, number = job

    def stop():
        return DONE.value >= number
    if stop():
        return None
    rng, folded = np.random.default_rng(seed), np.array(request['folded'])
    cell = Upright(request['apples'][grasp[1]][3])
    cell.rng = rng
    score, index, above, at, margins, cell.sunk = grasp
    size = size_class(request['apples'][index][3])
    others = [np.array([*a[:3], a[3] - 2 * PUSH]) for k, a in enumerate(request['apples']) if k != index]
    everything = [*others, np.array(request['apples'][index])]
    go = path(cell, np.array(request['start']), above, size, everything, False, rng, 1.5, stop, **MARGIN)
    if go is None:
        return None
    lifted = above.copy()
    lifted[5] = jaw(size, True)
    if 'ground' in request:
        laid = [np.array(a, float) for a in request.get('laid', ())]
        for cell.lean in LEANS:
            for spot in range(len(request['ground'])):
                found = None if stop() else lay(cell, request['ground'][spot], size, laid)
                if found is None:
                    continue
                goal, low, opened, away = found
                carry = over(cell, lifted, goal, size, [*others, *laid], rng, stop, **margins)
                home = None if carry is None else path(cell, away, folded, size, [*others, *laid], False, rng, 1.0, stop, **MARGIN)
                if home is not None:
                    return {'index': index, 'room': round(float(score), 4), 'go': [q.tolist() for q in go], 'down': at.tolist(), 'up': lifted.tolist(),
                            'carry': [q.tolist() for q in carry], 'spot': spot, 'lower': low.tolist(), 'open': opened.tolist(), 'away': away.tolist(),
                            'home': [q.tolist() for q in home]}
        return None
    for cell.lean in np.repeat(LEANS, 4):
        goal = cell.pose(GOALS[size], request['to'][rng.integers(len(request['to']))], np.degrees(jaw(size, True)), others)
        carry = None if goal is None else over(cell, lifted, goal, size, others, rng, stop, **margins)
        if carry is None:
            continue
        opened = goal.copy()
        opened[5] = jaw(size, False)
        home = path(cell, opened, folded, size, others, False, rng, 1.0, stop, **MARGIN)
        if home is not None:
            return {'index': index, 'room': round(float(score), 4), 'go': [q.tolist() for q in go], 'down': at.tolist(),
                    'up': lifted.tolist(), 'carry': [q.tolist() for q in carry], 'home': [q.tolist() for q in home]}
    return None


def plan(pool, request):
    """The apple with the most room around it, those on top of others first, and the first path found."""
    cell = Upright()
    apples, seed = [inside(cell, a) for a in request['apples']], request.get('seed', 0)
    if not apples:
        return None
    request = {**request, 'apples': apples}
    skip = set(request.get('skip', ()))
    tries = [k for k in range(len(apples)) if k not in skip]
    for seconds in (0.5, 1.5):                       # hard cases: search longer before giving up
        jobs = [(apples, request.get('avoid', ()), k, seed, seconds, request.get('deep', (0, DEEP))) for k in tries]
        found = [g for g in pool.imap_unordered(search, jobs, chunksize=1) if g is not None]
        # An apple that lies on others goes first, or it rolls over the front wall when they move
        found.sort(key=lambda g: (apples[g[1]][2] - apples[g[1]][3] / 2 - prototype.floor_height(apples[g[1]][0]) < STACKED, -g[0] - 0.05 * apples[g[1]][2]))
        for grasp in found[:3]:
            number = DONE.value + 1
            for answer in pool.imap_unordered(move, [(request, grasp, [seed, k], number) for k in range(WORKERS)], chunksize=1):
                if answer:
                    DONE.value = number
                    return answer
            DONE.value = number
    return None


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm(), step_deg=3.0)
    robot_layout.start(study)
    for size in SIZES:
        # The apple sits GAPS[size] away from the fixed finger: the poses of an apple wider by twice that
        POSES[size], GOALS[size] = layout.Poses(study, size + 2 * GAPS[size]), layout.Poses(study, size)
        HIGH[size] = high_poses(Upright(), size)
    arm = study.arm
    numbers = {k: getattr(arm, k).tolist() for k in ('joint_position', 'joint_rotation', 'stiffness', 'friction', 'mass', 'com')}
    with Pool(WORKERS) as pool:
        print(json.dumps({'ready': numbers}), flush=True)
        for line in sys.stdin:
            print(json.dumps({'answer': plan(pool, json.loads(line))}), flush=True)


if __name__ == '__main__':
    main()
