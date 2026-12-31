"""Layouts of the prototype (D34, D35): reach in the crate and on the ground, balance, camera views, and the scale drawing.

    env -u PYTHONPATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/robot_layout.py

Writes `reports/robot_layout.png` and `logs/robot_layout.json` (about 40 s, CPU only, 12 processes).
"""

from dataclasses import replace
import json
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

import warp as wp  # noqa: E402

from applepic_learning import layout, reach, so101  # noqa: E402
from applepic_learning.layout import Layout  # noqa: E402
from applepic_learning.prototype import CHOSEN, FOLD_MARGIN, FOLDED, HEAD_X, PILES, TRAY  # noqa: E402, F401

# First drafts, 10 cm above the ground, 20 cm wheels, caster at the back.
DRAFT = dict(wall=0.07, crate_z=0.105, cabin_z=0.10, wheel=(0.10, 0.28), battery=2.5)
DRAFTS = (
    Layout('A: arm beside the crate', arm=(0.08, 0.17, 0.15), yaw=-40, crates=((-0.13, 0.37, -0.20, 0.10),),
           cabin=(-0.335, -0.135), caster=(-0.25, 0.0, 0.04), camera=(-0.14, 0.05, 0.45), **DRAFT),
    Layout('B: arm ahead of the crate', arm=(0.21, 0.11, 0.15), yaw=-90, crates=((-0.145, 0.155, -0.25, 0.25),),
           cabin=(-0.35, -0.15), caster=(-0.30, 0.0, 0.04), camera=(-0.16, 0.0, 0.45), **DRAFT),
    Layout('C: arm between two crates', arm=(0.12, 0.0, 0.15), yaw=0,
           crates=((0.0, 0.31, 0.085, 0.335), (0.0, 0.31, -0.335, -0.085)), cabin=(-0.205, -0.005),
           caster=(-0.17, 0.0, 0.04), camera=(-0.02, 0.0, 0.45), **(DRAFT | {'wheel': (0.10, 0.365)})),
)
# Same robot with the motors at the back: axle under the cabin, caster under the crate.
REAR_DRIVE = replace(CHOSEN, name='rear drive', tray=(), apples=(), arm=(0.46, 0.11, 0.155), crates=((0.105, 0.405, -0.25, 0.25),),
                     cabin=(-0.10, 0.10), caster=(0.305, 0.0, 0.06), camera=(0.09, 0.0, 0.50), frame=())
LAYOUTS = (*DRAFTS, CHOSEN)
STEP = 0.02
PITCH, HALF_WIDTH, HALF_HEIGHT = np.radians(28), np.tan(np.radians(51)), np.tan(np.radians(33.5))   # head camera, 102 x 67 deg
STUDY = None


def start(study):
    global STUDY
    STUDY = study


def zone_row(job):
    """Ground cells of one row where apples of 6, 7.5 and 9 cm can be picked."""
    item, x, ys = job
    cell = layout.Cell(STUDY, item)
    poses = [layout.Poses(STUDY, d) for d in (0.060, 0.075, 0.090)]
    return [all(cell.picks(p, (x, y, p.diameter / 2)) for p in poses) for y in ys]


def zone_axes(item):
    x, y = item.arm[:2]
    return np.arange(x + 0.03, x + 0.36, STEP), np.arange(y - 0.31, y + 0.33, STEP)


def crate(item, zone):
    """Seats the arm can fill and empty, and paths to them from the middle and the corners of the pick zone."""
    if item.tray:                       # loose apples: scripts/check_crate.py, with Gazebo
        return {'seats': len(item.apples), 'missed': []}
    cell, poses, seats = layout.Cell(STUDY, item), layout.Poses(STUDY, layout.LARGEST), item.seats()
    done = cell.empties(poses, seats, item.rim)
    small = cell.empties(layout.Poses(STUDY, 0.060), item.seats(0.060), item.rim, seats)
    (x0, x1), (y0, y1) = zone
    starts = [(x, y, 0.145) for x in (x0 + 0.02, x1 - 0.02) for y in (y0 + 0.02, y1 - 0.02)]
    starts.append(((x0 + x1) / 2, (y0 + y1) / 2, 0.145))
    paths = [cell.path(poses, s, (*seats[i][:2], item.rim + 0.06)) for i in done for s in starts]
    return {'seats': len(seats), 'seats_emptied': len(done), 'small_apples_emptied': len(small), 'missed': [seats[i][:2].round(3).tolist()
                                                                        for i in range(len(seats)) if i not in done],
            'paths': f'{sum(paths)}/{len(paths)}'}


def footprint_distance(item, point):
    boxes = [*item.boxes(), ((item.arm[0] - 0.06, item.arm[1] - 0.06, 0), (item.arm[0] + 0.06, item.arm[1] + 0.06, 0))]
    return min(np.linalg.norm(point - np.clip(point, low[:2], high[:2])) for low, high in boxes)


def piles(item, zone):
    """The two places furthest apart where an apple can be put on a 15 cm pile beside the robot."""
    cell, poses = layout.Cell(STUDY, item), layout.Poses(STUDY, layout.LARGEST)
    x, y = item.arm[:2]
    grid = np.array([(a, b) for a in np.arange(x - 0.36, x + 0.37, 0.04) for b in np.arange(y - 0.36, y + 0.37, 0.04)])
    found = np.array([p for p in grid if footprint_distance(item, p) > 0.09
                      and cell.pose(poses, (*p, 0.20), 80) is not None])
    distance = np.linalg.norm(found[:, None] - found[None], axis=-1)
    i, j = np.unravel_index(distance.argmax(), distance.shape)
    return {'pile_distance': round(float(distance.max()), 2), 'piles': [found[i].round(2).tolist(), found[j].round(2).tolist()]}


def ground_crate(item, zone):
    """Best place of a 40 x 30 x 12 cm crate on the ground: how many of its 12 seats the arm can empty."""
    cell, poses = layout.Cell(STUDY, item), layout.Poses(STUDY, layout.LARGEST)
    best = (0, None)
    for sx, sy in ((0.40, 0.30), (0.30, 0.40)):
        for x in np.arange(item.arm[0], item.arm[0] + 0.5, 0.05):
            for y in np.arange(-0.6, 0.61, 0.05):
                area = (x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2)
                near = np.clip(item.arm[:2], (area[0], area[2]), (area[1], area[3]))
                corners = [np.clip((bx, by), (area[0], area[2]), (area[1], area[3]))
                           for low, high in item.boxes() for bx in (low[0], high[0]) for by in (low[1], high[1])]
                gap = min(footprint_distance(item, p) for p in (near, *corners))
                if gap < 0.02 or not 0.06 < np.linalg.norm(near - item.arm[:2]) < 0.2:
                    continue
                cell.boxes = [(np.array(a), np.array(b)) for a, b in (*item.boxes(), *layout.crate_boxes(*area, 0, 0.11))]
                nx, ny = (4, 3) if sx > sy else (3, 4)
                count = sum(cell.pose(poses, (a, b, 0.057), 80, tries=32) is not None
                            and cell.pose(poses, (a, b, 0.178), 55, tries=32) is not None
                            for a in np.linspace(area[0] + 0.055, area[1] - 0.055, nx)
                            for b in np.linspace(area[2] + 0.055, area[3] - 0.055, ny))
                best = max(best, (count, (round(float(x), 2), round(float(y), 2), sx, sy)), key=lambda t: t[0])
    return {'ground_crate_seats': f'{best[0]}/12', 'ground_crate': best[1]}


def image(points):
    """Depth and image coordinates of points relative to the head camera."""
    depth = points[..., 0] * np.cos(PITCH) - points[..., 2] * np.sin(PITCH)
    down = points[..., 0] * np.sin(PITCH) + points[..., 2] * np.cos(PITCH)
    return depth, points[..., 1] / np.maximum(depth, 1e-6), down / np.maximum(depth, 1e-6)


def random_poses(count, jaw_deg, seed):
    arm = STUDY.arm
    q = np.random.default_rng(seed).uniform(arm.lower + reach.LIMIT_MARGIN, arm.upper - reach.LIMIT_MARGIN, (count, 6))
    q[:, 5] = np.radians(jaw_deg)
    return q


def pile_tops():
    """Height of the highest apple of all the `PILES` on a 1 cm grid of the robot plane, with 2 cm around each."""
    x, y = np.meshgrid(np.arange(-0.40, 0.40, 0.01), np.arange(-0.40, 0.40, 0.01), indexing='ij')
    top = np.zeros_like(x)
    for a, b, c, d in (apple for pile in PILES for apple in pile):
        away = np.maximum(np.hypot(x - a, y - b) - FOLD_MARGIN, 0.0)
        top = np.maximum(top, np.where(away < d / 2, c + np.sqrt(np.maximum((d / 2) ** 2 - away ** 2, 0.0)), 0.0))
    return top


def view(item, zone, seed=5):
    """Ground seen by the head camera over a full crate, with the arm folded where it hides the least.

    Random poses, then small moves around the best one: run it with several seeds. Without a seed, only `FOLDED`.
    """
    cell, camera, seats = layout.Cell(STUDY, item), np.array(item.camera), item.seats()
    x, y = np.meshgrid(np.arange(item.arm[0], item.arm[0] + 2.3, 0.03), np.arange(-1.2, 1.21, 0.03), indexing='ij')
    ground = np.stack([x, y, np.full_like(x, 0.04)], -1).reshape(-1, 3)
    depth, u, v = image(ground - camera)
    seen = (depth > 0.02) & (np.abs(u) < HALF_WIDTH) & (np.abs(v) < HALF_HEIGHT)
    for t in np.linspace(0.03, 0.97, 120):
        ray = camera + t * (ground - camera)
        for low, high in item.boxes():
            if high[0] > camera[0] + 0.02:
                seen &= ~((ray > low) & (ray < high)).all(1)
        for seat in seats:
            seen &= np.linalg.norm(ray - seat, axis=1) > layout.LARGEST / 2
    (x0, x1), (y0, y1) = zone
    inside = (ground[:, 0] > x0) & (ground[:, 0] < x1) & (ground[:, 1] > y0) & (ground[:, 1] < y1)

    def cells(u, v):
        return ((u / 3 + 0.5) * 60).astype(int).clip(0, 59), ((v / 3 + 0.5) * 60).astype(int).clip(0, 59)
    front = max(item.arm[0] + 0.13, item.crate_front)
    limit = max(high[0] for _, high in item.frame) if item.tray else front + 0.03     # behind the bumper
    weight = np.where(inside, 5.0, 1.0) * seen
    best, tops = None, pile_tops()

    def improve(best, q):
        for chunk in np.array_split(q, max(1, len(q) // 250)):
            chunk = chunk[~cell.collides(chunk, layout.LARGEST, seats, holding=False, margin=FOLD_MARGIN if item.frame else 0.0)]
            if not len(chunk):
                continue
            cloud = cell.world(np.concatenate(list(cell.links(chunk)[0].values()), axis=1))
            if item.tray:
                column = ((cloud[..., :2] + 0.40) / 0.01).round().astype(int).clip(0, len(tops) - 1)
                clear = (cloud[..., 2] > tops[column[..., 0], column[..., 1]] + FOLD_MARGIN).all(1)
                chunk, cloud = chunk[clear], cloud[clear]
            for joints, points in zip(chunk, cloud):
                if np.abs(points[:, 1]).max() > 0.31 or points[:, 0].max() > limit or points[:, 2].min() < 0.10:
                    continue
                d, pu, pv = image(points - camera)
                mask = np.zeros((60, 60), bool)
                mask[cells(pu[d > 0.02], pv[d > 0.02])] = True
                mask[1:] |= mask[:-1]
                mask[:, 1:] |= mask[:, :-1]
                hidden = mask[cells(u, v)]
                cost = weight[hidden].sum() + 200 * points[:, 2].max()
                if best is None or cost < best[0]:
                    best = (cost, joints, hidden, points[:, 2].max())
        return best
    q = random_poses(90_000, 0, seed or 0)
    q[:, 4] *= 0.5
    position, rotation = STUDY.arm.forward(q)
    keep = np.ones(len(q), bool)
    for p in (position[:, 5] + rotation[:, 5] @ np.array([0, 0, -0.1]), position[:, 3], position[:, 4]):
        p = cell.world(p)
        keep &= (np.abs(p[:, 1]) < 0.285) & (p[:, 0] < front) & (p[:, 0] > camera[0] + 0.03) & (p[:, 2] > 0.13) & (p[:, 2] < 0.48)
    best = improve(best, FOLDED[None] if seed is None else q[keep][:9000 if item.tray else 3500])
    rng, margin = np.random.default_rng(seed), reach.LIMIT_MARGIN
    for spread in np.radians((12, 6, 3)):
        if best and seed is not None:
            moves = rng.normal(0, spread, (500, 6)) * (1, 1, 1, 1, 1, 0)
            best = improve(best, np.clip(best[1] + moves, STUDY.arm.lower + margin, STUDY.arm.upper - margin))
    lane = seen & (np.abs(ground[:, 1]) < 0.05)
    result = {'first_ground_seen': round(float(ground[lane, 0].min()), 2)}
    if best:
        far = seen & (ground[:, 0] > x1)
        result |= {'fold_cost': round(float(best[0])),
                   'zone_seen_percent': round(100 * float((seen & inside & ~best[2]).sum() / inside.sum())),
                   'far_ground_hidden_percent': round(100 * float((far & best[2]).sum() / far.sum()), 1),
                   'folded_deg': np.degrees(best[1]).round(1).tolist(), 'folded_top': round(float(best[3]), 2)}
    return result


def inspection(item, zone):
    """Share of the surface of a held apple the cameras can see. The skin hidden by the fingers counts as seen."""
    cell, camera, diameter = layout.Cell(STUDY, item), np.array(item.camera), 0.075
    q = random_poses(300_000, 50, 7)
    position, rotation = STUDY.arm.forward(q)
    apple = cell.world(position[:, 5] + rotation[:, 5] @ reach.grip_point(diameter))
    to_camera = camera - apple
    distance = np.linalg.norm(to_camera, axis=1)
    depth, u, v = image(-to_camera)
    keep = (depth > 0.05) & (np.abs(u) < 1.0) & (np.abs(v) < 0.55) & (distance > 0.18) & (distance < 0.32)
    q = q[keep][:6000]
    q = q[~cell.collides(q, diameter, item.seats())]
    skin = np.random.default_rng(1).normal(size=(1500, 3))
    skin /= np.linalg.norm(skin, axis=1)[:, None]
    seen = np.zeros(len(skin), bool)
    for chunk in np.array_split(q, max(1, len(q) // 200)):
        links, position, rotation = cell.links(chunk)
        cloud = cell.world(np.concatenate([links[name] for name in so101.LINKS[2:]], axis=1))
        apple = cell.world(position + rotation @ reach.grip_point(diameter))
        for points, centre, turn in zip(cloud, apple, rotation):
            direction = camera - centre
            length = np.linalg.norm(direction)
            direction /= length
            along = (points - centre) @ direction
            aside = np.linalg.norm(points - centre - along[:, None] * direction, axis=1)
            if not ((along > 0.03) & (along < length) & (aside < 0.03)).any():
                seen |= skin @ (direction @ cell.turn @ turn) > 0.35
    wrist = layout.WRIST_CAMERA - reach.grip_point(diameter)
    by_wrist = skin @ (wrist / np.linalg.norm(wrist)) > 0.35
    return {'skin_seen_by_head_percent': round(100 * float(seen.mean())),
            'skin_seen_by_wrist_percent': round(100 * float(by_wrist.mean()))}


def torque(item, zone):
    """Most loaded joint over the pick zone with a 250 g apple held, in % of the stall torque, per camera weight."""
    cell, poses, arm = layout.Cell(STUDY, item), layout.Poses(STUDY, layout.LARGEST), STUDY.arm
    worst = dict.fromkeys((0.0, 0.012, 0.030, 0.055), 0.0)
    (x0, x1), (y0, y1) = zone
    for x in np.linspace(x0 + 0.01, x1 - 0.01, 4):
        for y in np.linspace(y0 + 0.01, y1 - 0.01, 4):
            q = cell.pose(poses, (x, y, 0.145), 55, tries=80, least_torque=True)
            if q is not None:
                bare = arm.gravity_torque(q)
                apple = arm.gravity_torque(q, 0.25, reach.grip_point(layout.LARGEST))
                for mass in worst:
                    load = apple + arm.gravity_torque(q, mass, layout.WRIST_CAMERA) - bare
                    worst[mass] = max(worst[mass], float(np.abs(load).max()))
    return {'torque_percent_per_camera_g': {round(1000 * m): round(100 * t / layout.SERVO_TORQUE) for m, t in worst.items()}}


def run(job):
    function, item, zone, *seed = job
    return item.name, function(item, zone, *seed)


def balances(item):
    x, y = item.arm[:2]
    cases = {'empty': (0.0, None), 'full, arm ahead': (2.5, (x + 0.33, y, 0.25)),
             'full, arm left': (2.5, (x, y + 0.33, 0.25)), 'full, arm ahead right': (2.5, (x + 0.24, y - 0.23, 0.25))}
    found = {}
    for name, (apples, tip) in cases.items():
        b = layout.balance(item, apples, tip)
        found[name] = {'mass': round(b['mass'], 1), 'tilt_deg': round(b['tilt_deg']), 'drive_percent': round(100 * b['drive_share'])}
    return found


def draw(item, result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    figure, (top, side) = plt.subplots(1, 2, figsize=(19, 9.4), width_ratios=(1, 1.15), layout='constrained')
    wood, steel, ink, blue, red, green = '#d9b98a', '#cfd8dc', '#3a3f47', '#4a90d9', '#c0392b', '#3f8f5b'
    apple_colour, box_colour, card = '#e57368', '#8e9aa3', '#b7c9a8'

    def plan(x0, x1, y0, y1, **style):
        top.add_patch(Rectangle((-100 * y1, 100 * x0), 100 * (y1 - y0), 100 * (x1 - x0), **({'ec': ink} | style)))

    def disc(x, y, r, **style):
        top.add_patch(Circle((-100 * y, 100 * x), 100 * r, **style))

    def label(axis, x, y, text, **style):
        axis.text(x, y, text, **({'ha': 'center', 'va': 'center', 'fontsize': 9} | style))

    (c0, c1, d0, d1), (b0, b1), (ax, ay, az) = item.crates[0], item.cabin, item.arm
    radius, wy = item.wheel
    disc(ax, ay, 0.33, fc=blue, alpha=0.10, ec=blue)
    plan(b0, b1, -0.25, 0.25, fc=steel, lw=2)
    plan(b0 + 0.01, b1 - 0.02, -0.24, -0.06, fc=box_colour)
    plan(b0 + 0.01, b1 - 0.02, 0.06, 0.24, fc=card)
    label(top, 15, 100 * (b0 + b1) / 2, 'battery\n30 Ah')
    label(top, -15, 100 * (b0 + b1) / 2, 'computer, drivers,\n12 V and 5 V')
    disc(HEAD_X, 0, 0.05, fc='white', ec=ink, zorder=5)
    plan(HEAD_X + 0.06, item.camera[0], -0.01, 0.01, fc=ink, zorder=6)
    label(top, 0, 100 * HEAD_X, 'GPS\n(top)', fontsize=8, zorder=6)
    if item.tray:
        tilt, x, _, length, step, step_y, _, _, guides = item.tray
        outline = [(x - length, d0), (x, d0), (x, step_y), (x - step, step_y), (x - step, d1), (x - length, d1)]
        top.add_patch(Polygon([(-100 * b, 100 * a) for a, b in outline], fc=wood, ec='#7a5a2b', lw=2.5))
        for a0, a1, b0_, b1_, _ in guides:
            top.plot((-100 * a1, -100 * b1_), (100 * (x + a0), 100 * (x + b0_)), color='#7a5a2b', lw=3)
        top.annotate('', (12, 100 * x - 6), (12, 100 * x - 30), arrowprops={'arrowstyle': '->', 'color': 'white', 'lw': 4}, zorder=9)
        label(top, 12, 100 * x - 33, f'floor {tilt:.0f}° down', color='white', weight='bold', zorder=9)
    else:
        plan(c0, c1, d0, d1, fc=wood, ec='#7a5a2b', lw=2.5)
    for s in (1, -1):
        plan(-radius, radius, s * wy - 0.025, s * wy + 0.025, fc=ink)
        plan(-0.021, 0.021, s * 0.205 - 0.05, s * 0.205 + 0.05, fc='none', ls='--', lw=1.5, zorder=7)
    label(top, 20.5, 0, 'motor\nbelow', fontsize=7, zorder=8)
    label(top, -20.5, 0, 'motor\nbelow', fontsize=7, zorder=8)
    for x, y, _ in item.seats():
        out = [round(float(x), 3), round(float(y), 3)] in result['missed']
        disc(x, y, 0.045, fc='#eeeeee' if out else apple_colour, ec='#999999' if out else red, ls='--' if out else '-', alpha=0.9)
        if out:
            label(top, -100 * y, 100 * x, 'out of\nreach', fontsize=7)
    plan(ax - 0.055, ax + 0.06, ay - 0.08, ay + 0.08, fc='#efe2cb', lw=1.5)
    disc(ax, ay, 0.05, fc='white', ec='black', lw=2, zorder=5)
    label(top, -100 * ay, 100 * ax, 'arm', zorder=6)
    (x0, x1), (y0, y1) = result['zone']
    plan(x0, x1, y0, y1, fc='none', ec=green, lw=3)
    label(top, -50 * (y0 + y1), 50 * (x0 + x1), f'pick zone\n{100 * (x1 - x0):.0f} x {100 * (y1 - y0):.0f} cm', color=green, weight='bold')
    for (x, y), colour, name in zip(result['piles'], ('#8a5a2b', green), ('pile 1', 'pile 2')):
        disc(x, y, 0.09, fc=colour, alpha=0.25, ec=colour)
        label(top, -100 * y, 100 * x, name)
    disc(item.caster[0], 0, item.caster[2], fc='none', ec=ink, ls=':', lw=2)
    plan(item.camera[0] - 0.015, item.camera[0] + 0.015, -0.045, 0.045, fc='black', zorder=6)
    top.annotate('head camera', (-4.5, 100 * item.camera[0]), (-46, 100 * item.camera[0] + 6), arrowprops={'arrowstyle': '-'}, fontsize=9)
    front = max(ax + 0.06, item.crate_front, *(high[0] for _, high in item.frame))
    for a, b, text in (((-30.5, -48), (30.5, -48), '61 cm'), ((44, 100 * b0), (44, 100 * front), f'{100 * (front - b0):.0f} cm')):
        top.annotate('', a, b, arrowprops={'arrowstyle': '<->', 'color': ink})
        label(top, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, text, backgroundcolor='white')
    top.set(xlim=(-50, 50), ylim=(-52, 50), aspect='equal', xlabel='cm', ylabel='cm ahead of the drive axle',
            title='From above, front of the robot at the top')

    def profile(x0, x1, z0, z1, **style):
        side.add_patch(Rectangle((100 * x0, 100 * z0), 100 * (x1 - x0), 100 * (z1 - z0), **({'ec': ink} | style)))
    side.axhline(0, color='#6b8e23', lw=3)
    profile(b0, b1, item.cabin_z, 0.36, fc=steel, lw=2)
    profile(b0 + 0.01, b1 - 0.02, item.cabin_z + 0.01, 0.285, fc=box_colour)
    profile(b0 + 0.01, b1 - 0.02, 0.295, 0.35, fc=card)
    label(side, 50 * (b0 + b1), 21.5, 'battery')
    label(side, 50 * (b0 + b1), 32.2, 'electronics')
    cx, cz = 100 * item.camera[0], 100 * item.camera[2]
    profile(HEAD_X - 0.06, HEAD_X + 0.06, 0.36, item.camera[2] + 0.02, fc=steel, lw=2)
    profile(HEAD_X + 0.06, item.camera[0], item.camera[2] - 0.01, item.camera[2] + 0.01, fc=ink)
    side.add_patch(Circle((cx, cz), 1.7, fc='black', zorder=5))
    profile(HEAD_X - 0.05, HEAD_X + 0.05, item.camera[2] + 0.022, item.camera[2] + 0.037, fc='white')
    side.annotate('RTK antenna on a\n10 cm metal plate', (100 * HEAD_X - 3, cz + 3.7), (100 * HEAD_X - 29, 66), arrowprops={'arrowstyle': '-'}, fontsize=9)
    side.annotate('head camera', (cx, cz), (cx + 10, 66), arrowprops={'arrowstyle': '-'}, fontsize=9)
    side.plot((cx, 100 * result['first_ground_seen']), (cz, 0), color=blue)
    label(side, 100 * result['first_ground_seen'] + 2, -4, f'ground seen from\n{100 * result["first_ground_seen"]:.0f} cm', color='#2b6cb0')
    for x, _, z in item.seats():
        side.add_patch(Circle((100 * x, 100 * z), 4.5, fc=apple_colour, ec=red))
    if item.tray:
        _, _, _, length, step, _, wall, front_wall, _ = item.tray
        origin, turn, _ = layout.Cell(STUDY, item).tray
        for corners in ([(-length, 0), (-step, 0), (-step, layout.FLOOR + wall), (-length, layout.FLOOR + wall)],
                        [(-step, 0), (0, 0), (0, layout.FLOOR + front_wall), (-step, layout.FLOOR + front_wall)]):
            points = [origin + turn @ np.array([a, 0, b]) for a, b in corners]
            side.add_patch(Polygon([(100 * p[0], 100 * p[2]) for p in points], fc=wood, ec='#7a5a2b', lw=2, alpha=0.55))
        label(side, -15, 12.5, 'removable crate, floor 5° down', fontsize=8)
    else:
        profile(c0, c1, item.crate_z, item.rim, fc=wood, ec='#7a5a2b', lw=2)
        label(side, 50 * (c0 + c1), 100 * (item.crate_z + item.rim) / 2, 'removable crate')
    side.add_patch(Circle((0, 100 * radius), 100 * radius, fc='none', ec=ink, lw=2.5, zorder=5))
    side.add_patch(Circle((0, 100 * radius), 2.1, fc=box_colour, ec=ink, zorder=6))
    side.add_patch(Circle((100 * item.caster[0], 100 * item.caster[2]), 100 * item.caster[2], fc='#777777', ec=ink))
    label(side, 0, -4, f'drive wheels, {200 * radius:.0f} cm')
    label(side, 100 * item.caster[0], -4, f'caster, {200 * item.caster[2]:.0f} cm')
    profile(ax - 0.055, ax + 0.06, az - 0.03, az, fc='#efe2cb')
    cell, arm = layout.Cell(STUDY, item), STUDY.arm
    spot = (100 * x1 - 6, 50 * (y0 + y1))
    pick = cell.pose(layout.Poses(STUDY, layout.LARGEST), (spot[0] / 100, spot[1] / 100, 0.045), 80, tries=400)
    for q, colour, name in ((pick, blue, 'arm picking'), (np.radians(result['folded_deg']), '#9a9a9a', 'arm folded')):
        position, rotation = arm.forward(q)
        points = cell.world(np.array([*position[1:6], position[5] + rotation[5] @ np.array([0, 0, -0.1])]))
        points = np.concatenate([[(ax, ay, az)], points])
        side.plot(100 * points[:, 0], 100 * points[:, 2], '-o', color=colour, lw=6, alpha=0.85, label=name)
        camera = cell.world(position[5] + rotation[5] @ layout.WRIST_CAMERA)
        side.plot(100 * camera[0], 100 * camera[2], 's', color='black', ms=9)
    side.add_patch(Circle((spot[0], 4.5), 4.5, fc=apple_colour, ec=red))
    side.plot([], [], 's', color='black', label='wrist camera')
    side.annotate('', (-14, 0), (-14, 100 * item.crate_z), arrowprops={'arrowstyle': '<->', 'color': ink})
    label(side, -18.5, 7.5, f'{100 * item.crate_z:.0f} cm')
    side.legend(loc='upper right', fontsize=9)
    side.set(xlim=(-62, 62), ylim=(-9, 72), aspect='equal', xlabel='cm ahead of the drive axle',
             title='From the left, front of the robot on the right')
    figure.suptitle('ApplePic prototype layout (D34, D35): principle drawing to scale, not a construction plan')
    figure.savefig('reports/robot_layout.png', dpi=80)


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm(), step_deg=3.0)
    start(study)
    results = {}
    with Pool(12, start, (study,)) as pool:
        jobs = [(item, x, zone_axes(item)[1]) for item in LAYOUTS for x in zone_axes(item)[0]]
        rows = iter(pool.map(zone_row, jobs, chunksize=1))
        for item in LAYOUTS:
            xs, ys = zone_axes(item)
            ok = np.array([next(rows) for _ in xs])
            size, i, j = reach.largest_square(ok)
            corner = np.array([xs[i], ys[j]]) - STEP / 2
            zone = [[round(float(c), 3), round(float(c + size * STEP), 3)] for c in corner]
            results[item.name] = {'zone_cm': round(100 * size * STEP), 'zone': zone, 'balance': balances(item)}
        jobs = [(f, item, results[item.name]['zone']) for f in (ground_crate, inspection, torque) for item in (CHOSEN,)]
        jobs += [(f, item, results[item.name]['zone']) for f in (crate, piles) for item in LAYOUTS]
        seeds = (5, 11, 12, 13, 14, 15, 16, 17) if '--fold' in sys.argv else (None,)
        jobs += [(view, item, results[item.name]['zone'], seed) for item in LAYOUTS for seed in (seeds if item.tray else (5, 11, 12, 13))]
        for name, found in pool.imap_unordered(run, jobs, chunksize=1):
            if found.get('fold_cost', 0) <= results[name].get('fold_cost', np.inf):   # best seed of `view`
                results[name] |= found
    results[REAR_DRIVE.name] = {'balance': balances(REAR_DRIVE)}
    draw(CHOSEN, results[CHOSEN.name])
    Path('logs').mkdir(exist_ok=True)
    text = json.dumps(results, indent=1)
    Path('logs/robot_layout.json').write_text(text + '\n')
    for name, result in results.items():
        print(name, json.dumps(result))


if __name__ == '__main__':
    main()
