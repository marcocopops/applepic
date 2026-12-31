"""Arm planner for the checks of the crate (D35), used by ../scripts/check_crate.py and ../scripts/check_arm_tour.py.

Reads one JSON request per line on stdin, answers with one JSON line on stdout. Robot frame, metres, radians.
  {"crates": [[[x, y, z, diameter], ...], ...]}   for each crate, an apple the arm can take out now, or null
  {"take": [x, y, z, diameter], "others": [...], "to": [[x, y, z], ...], "start": q, "folded": q}   joint paths of one pick and
  place, to any of these goals
"""

import json
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parents[1]))

import warp as wp  # noqa: E402

import robot_layout  # noqa: E402
from applepic_learning import layout, reach, so101  # noqa: E402

LIFT = 0.05
UPRIGHT = 0.08       # m per rad: the gripper may lean a little while it goes up, the wrist is near its limit
PUSH = 0.005          # m, how far a finger may push a loose apple aside
SIZES = (0.060, 0.075, 0.090)
POSES = {}


def poses(diameter):
    size = min(SIZES, key=lambda s: abs(s - diameter))
    if size not in POSES:
        POSES[size] = layout.Poses(robot_layout.STUDY, size)
    return POSES[size]


def jaw(diameter, holding):
    """Jaw angle: wide open around the apple, or closed on it."""
    if holding:
        return np.radians(55 if diameter > 0.075 else 45)
    return np.radians(80 if diameter > 0.075 else 65)


def free(cell, a, b, diameter, apples, holding, step=0.04, **margins):
    count = max(2, int(np.abs(b - a).max() / step) + 1)
    line = a + np.linspace(0, 1, count)[:, None] * (b - a)
    # Every eighth pose first: a line that is blocked is often found out at once
    parts = [line[::8], *(line[k::8] for k in range(1, 8))]
    return not any(cell.collides(part, diameter, apples, holding=holding, **margins).any() for part in parts if len(part))


def raised(cell, q, diameter, move, upright=UPRIGHT):
    """The pose with the held apple moved by `move`, the gripper turning as little as possible (`upright`: m per rad)."""
    def centre(joints):
        position, rotation = cell.arm.forward(joints)
        return cell.world(position[:, 5] + rotation[:, 5] @ reach.grip_point(diameter)), cell.world(
            position[:, 5] + rotation[:, 5] @ np.array([0, 0, -1.0])) - cell.world(position[:, 5])
    q = q.copy()
    start, down = centre(q[None])
    goal = start[0] + move
    for _ in range(30):
        probes = q + np.vstack([np.zeros(6), 1e-4 * np.eye(6)[:5]])
        places, axes = centre(probes)
        error = np.concatenate([goal - places[0], upright * (down[0] - axes[0])])
        if np.linalg.norm(error[:3]) < 0.002:
            break
        jacobian = np.concatenate([places[1:] - places[0], upright * (axes[1:] - axes[0])], axis=1).T / 1e-4
        q[:5] += np.clip(np.linalg.solve(jacobian.T @ jacobian + 1e-4 * np.eye(5), jacobian.T @ error), -0.2, 0.2)
        q = np.clip(q, cell.arm.lower + 0.02, cell.arm.upper - 0.02)
    return q if np.linalg.norm(goal - centre(q[None])[0][0]) < 0.01 else None


def grasp(cell, apple, others, tries=12, samples=60):
    """(above, at the apple) with the jaw open: down between the other apples, then up with it, straight or a little aside."""
    size = apple[3]
    for _ in range(tries):
        q = cell.pose(poses(size), apple[:3], np.degrees(jaw(size, False)), others, tries=samples)
        if q is None:
            continue
        for aside in ((0.0, 0.0), *cell.rng.uniform(-0.04, 0.04, (3, 2))):
            above = raised(cell, q, size, (*aside, LIFT))
            if above is None:
                continue
            held, held_above = q.copy(), above.copy()
            held[5] = held_above[5] = jaw(size, True)
            if free(cell, held, held_above, size, others, True) and free(cell, above, q, size, others, False):
                return above, q
    return None


def path(cell, start, end, diameter, apples, holding, rng, seconds=8.0, stop=lambda: False, sample=None, **margins):
    """Collision-free joint path: two random trees that grow towards each other, then shortcuts. Gives up when `stop()` is true.

    `margins`: see `Cell.collides`. `sample`: draws a pose to grow towards, anywhere in the joint limits by default.
    """
    lower, upper = cell.arm.lower + 0.05, cell.arm.upper - 0.05
    if cell.collides(np.array([start, end]), diameter, apples, holding=holding, **margins).any():
        return None
    if free(cell, start, end, diameter, apples, holding, **margins):
        return [start, end]
    trees, limit = [([start], [-1]), ([end], [-1])], time.monotonic() + seconds

    def extend(tree, goal):
        nodes = np.array(tree[0])
        near = np.abs(nodes - goal).max(1).argmin()
        way = goal - nodes[near]
        length = np.abs(way).max()
        q = goal if length < 0.5 else nodes[near] + 0.5 * way / length
        if free(cell, nodes[near], q, diameter, apples, holding, **margins):
            tree[0].append(q)
            tree[1].append(near)
            return q
        return None

    def back(tree):
        i, line = len(tree[0]) - 1, []
        while i >= 0:
            line.append(tree[0][i])
            i = tree[1][i]
        return line
    while time.monotonic() < limit and not stop():
        for k in (0, 1):
            goal = sample() if sample else rng.uniform(lower, upper)
            goal[5] = start[5] if holding else rng.uniform(0, 1.2)
            q = extend(trees[k], goal)
            while q is not None:
                r = extend(trees[1 - k], q)
                if r is None:
                    break
                if np.allclose(r, q):
                    line = back(trees[k])[::-1] + back(trees[1 - k])[1:]
                    line = line[::-1] if k else line
                    for _ in range(200):
                        if len(line) < 3:
                            break
                        i, j = sorted(rng.choice(len(line), 2, replace=False))
                        if j - i > 1 and free(cell, line[i], line[j], diameter, apples, holding, **margins):
                            line = line[:i + 1] + line[j:]
                    return line
    return None


def first(job):
    """Index of an apple that can be lifted out of this crate, the one nearest to the arm first."""
    crate, seed = job
    cell = layout.Cell(robot_layout.STUDY, robot_layout.CHOSEN)
    cell.rng = np.random.default_rng(seed)
    crate = [np.array(a) for a in crate]
    around = [np.array([*a[:3], a[3] - 2 * PUSH]) for a in crate]
    for i in sorted(range(len(crate)), key=lambda k: np.linalg.norm(crate[k][:2] - cell.pan)):
        if grasp(cell, crate[i], [a for k, a in enumerate(around) if k != i]) is not None:
            return i
    return None


def transfer(job):
    """Joint paths: `go` to above the apple, `down`, then holding it `carry` to above the goal; `home` with an empty gripper."""
    request, seed = job
    rng, folded = np.random.default_rng(seed), np.array(request['folded'])
    cell = layout.Cell(robot_layout.STUDY, robot_layout.CHOSEN)
    cell.rng = rng
    apple, others = np.array(request['take']), [np.array([*a[:3], a[3] - 2 * PUSH]) for a in request['others']]
    found = grasp(cell, apple, others)
    if found is None:
        return None
    above, at = found
    size = apple[3]
    everything = [*others, apple]
    go = path(cell, np.array(request['start']), above, size, everything, False, rng)
    if go is None:
        return None
    lifted = above.copy()
    lifted[5] = jaw(size, True)
    for _ in range(12):
        goal = cell.pose(poses(size), request['to'][rng.integers(len(request['to']))], np.degrees(jaw(size, True)), others)
        carry = None if goal is None else path(cell, lifted, goal, size, others, True, rng, 2.0)
        if carry is not None:
            opened = goal.copy()
            opened[5] = jaw(size, False)
            home = path(cell, opened, folded, size, others, False, rng, 4.0)
            if home is not None:
                return {'go': [q.tolist() for q in go], 'down': at.tolist(), 'up': lifted.tolist(),
                        'carry': [q.tolist() for q in carry], 'home': [q.tolist() for q in home]}
    return None


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm(), step_deg=3.0)
    robot_layout.start(study)
    for size in SIZES:
        poses(size)                      # before the fork: shared by the processes
    with Pool(12) as pool:
        print(json.dumps({'ready': True}), flush=True)
        for line in sys.stdin:
            request = json.loads(line)
            if 'crates' in request:
                crates, seeds = request['crates'], request.get('seeds', 1)
                found = pool.map(first, [(c, s) for c in crates for s in range(seeds)], chunksize=1)
                answer = [next((k for k in found[i * seeds:(i + 1) * seeds] if k is not None), None) for i in range(len(crates))]
            else:
                plans = [p for p in pool.map(transfer, [(request, s) for s in range(12)], chunksize=1) if p]
                answer = min(plans, key=lambda p: sum(np.abs(np.diff(p[k], axis=0)).max(1).sum() for k in ('go', 'carry', 'home')),
                             default=None)
            print(json.dumps({'answer': answer}), flush=True)


if __name__ == '__main__':
    main()
