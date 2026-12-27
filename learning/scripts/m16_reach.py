"""M16: reach of the SO-101 on the ApplePic chassis, holding torques, basket drop and stowed pose.

    env -u PYTHONPATH .venv/bin/python scripts/m16_reach.py

Writes `reports/m16_reach.png` and `logs/m16_reach.json` (about 1 min, CPU only).
"""

import json
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

import warp as wp  # noqa: E402

from applepic_learning import chassis, reach, so101  # noqa: E402
from applepic_learning.mount import ARM_MOUNT, BASKET, PICK_ZONE  # noqa: E402

DIAMETERS = (0.060, 0.075, 0.090)
MOUNTS = (ARM_MOUNT, reach.Mount('front centre', 0.447, -0.02, 0.15), reach.Mount('on the chassis', 0.351, -0.02, 0.25))
XS, YS = np.arange(0.42, 0.86, 0.02) + 0.01, np.arange(-0.38, 0.62, 0.02) + 0.01
STUDY = None


def start(study):
    global STUDY
    STUDY = study


def cell_map(job):
    mount, diameter = job
    return STUDY.map(mount, diameter, XS, YS, tries=48)


def camera_sees(points):
    """Points inside the part of the image the mission uses (constants of `applepic_mission/coverage.py`)."""
    pitch, half_width = 0.85, np.tan(1.3 / 2) * 0.85
    d = points - np.array([0.35, 0.0, 0.50])
    forward = d[..., 0] * np.cos(pitch) - d[..., 2] * np.sin(pitch)
    up = d[..., 0] * np.sin(pitch) + d[..., 2] * np.cos(pitch)
    return (forward > 0.01) & (np.abs(d[..., 1]) < half_width * forward) & (np.abs(up) < 0.75 * half_width * forward)


def world_points(study, q, links=so101.LINKS):
    position, rotation = study.arm.forward(q)
    return np.concatenate([
        (position[:, None, i] + study.points[link] @ rotation[:, i].swapaxes(-1, -2)) @ reach.FORWARD.T
        + ARM_MOUNT.origin for i, link in enumerate(so101.LINKS) if link in links], axis=1)


def random_poses(arm, count, jaw_deg, seed):
    margin = reach.LIMIT_MARGIN
    q = np.random.default_rng(seed).uniform(arm.lower + margin, arm.upper - margin, (count, 6))
    q[:, 5] = np.radians(jaw_deg)
    return q


def basket_drop(study, diameter=0.09):
    """A pose dropping the largest apple in the basket, reached in a straight joint line from the zone centre."""
    arm, (low, high) = study.arm, np.array(BASKET)
    radius = diameter / 2
    chosen, tested = None, 0
    for seed in range(4):
        q = random_poses(arm, 300_000, 55, seed)
        apple, down = [], []
        for chunk in np.array_split(q, 20):
            position, rotation = arm.forward(chunk)
            apple.append((position[:, 5] + rotation[:, 5] @ reach.grip_point(diameter)) @ reach.FORWARD.T)
            down.append(rotation[:, 5, 2, 2])
        apple, down = np.concatenate(apple) + ARM_MOUNT.origin, np.concatenate(down)
        above = ((apple[:, :2] > low[:2] + radius) & (apple[:, :2] < high[:2] - radius)).all(1)
        above &= (apple[:, 2] > high[2] + radius + 0.01) & (apple[:, 2] < high[2] + radius + 0.12) & (down > 0.3)
        q, apple = q[above], apple[above]
        free = ~study.collides(ARM_MOUNT, q, diameter, (BASKET,))
        q, apple = q[free], apple[free]
        tested += len(q)
        start_q = holding_pose(study, np.mean(PICK_ZONE, axis=1), diameter)
        blend = np.linspace(0, 1, 41)[:, None]
        # Deepest in the basket first.
        for index in np.argsort(apple[:, 0]):
            path = start_q + blend * (q[index] - start_q)
            if not study.collides(ARM_MOUNT, path, diameter, (BASKET,)).any():
                ratio = np.abs(arm.gravity_torque(path, 0.25, reach.grip_point(diameter))) / arm.effort_limit[:5]
                candidate = {'joints_deg': np.degrees(q[index]).round(1).tolist(),
                             'apple': apple[index].round(3).tolist(),
                             'path_peak_torque_percent': (100 * ratio.max(0)).round(1).tolist()}
                if chosen is None or candidate['apple'][0] < chosen['apple'][0]:
                    chosen = candidate
                break
    return {'collision_free_drop_poses': tested, 'deepest_with_straight_path': chosen}


def holding_pose(study, cell, diameter, jaw_deg=55):
    """Least loaded collision-free pose holding an apple 10 cm above `cell`."""
    q, radius, bearing, torque = study.table(ARM_MOUNT, diameter, reach.HOLD_HEIGHT)
    pan = ARM_MOUNT.origin[:2] + reach.FORWARD[:2, :2] @ study.arm.joint_position[0, :2]
    offset = reach.FORWARD[:2, :2].T @ (np.asarray(cell) - pan)
    index = np.flatnonzero(np.abs(radius - np.hypot(*offset)) < reach.CELL / 4)
    q, torque = q[index].copy(), torque[index]
    turn = (np.arctan2(offset[1], offset[0]) - bearing[index] + np.pi) % (2 * np.pi) - np.pi
    q[:, 0], q[:, 5] = study.pan_sign * turn, np.radians(jaw_deg)
    inside = ((q > study.arm.lower + 0.05) & (q < study.arm.upper - 0.05)).all(1)
    q, torque = q[inside], torque[inside]
    q = q[np.argsort((torque / study.arm.effort_limit[:5]).max(1))]
    return q[np.flatnonzero(~study.collides(ARM_MOUNT, q[:3000], diameter))[0]]


def stowed_pose(study):
    """Closed gripper, inside the bumper width, above the apples, as little in the image as possible."""
    moving = so101.LINKS[1:]
    q = np.concatenate([random_poses(study.arm, 60_000, 0, seed) for seed in (10, 11)])
    tips = study.arm.forward(q)[0][:, 5] @ reach.FORWARD.T + ARM_MOUNT.origin
    q = q[(tips[:, 0] < 0.55) & (np.abs(tips[:, 1]) < 0.30) & (tips[:, 2] > 0.13)]
    best = None
    for chunk in np.array_split(q, max(1, len(q) // 2000)):
        points = world_points(study, chunk, moving)
        fits = (np.abs(points[..., 1]).max(1) < 0.305) & (points[..., 2].min(1) > 0.12)
        chunk, points = chunk[fits], points[fits]
        if not len(chunk):
            continue
        free = ~study.collides(ARM_MOUNT, chunk, 0.01, (BASKET,))
        for joints, cloud in zip(chunk[free], points[free]):
            key = (camera_sees(cloud).mean(), cloud[:, 0].max())
            if best is None or key < best[0]:
                best = (key, joints, cloud)
    if best is None:
        return None
    (seen, front), joints, cloud = best
    base = world_points(study, np.zeros((1, 6)), ('base',))
    return {'joints_deg': np.degrees(joints).round(1).tolist(), 'arm_in_view_percent': round(100 * seen, 1),
            'base_in_view_percent': round(100 * camera_sees(base).mean(), 1), 'front_x': round(float(front), 3),
            'lowest_z': round(float(cloud[:, 2].min()), 3)}


def draw(maps, worst):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    figure, axes = plt.subplots(1, 3, figsize=(15, 4.8), sharey=True, layout='constrained')
    for axis, mount in zip(axes, MOUNTS):
        ok = maps[mount]
        shade = np.where(ok, 100 * np.nan_to_num(worst[mount]).max(-1), np.nan)
        mesh = axis.pcolormesh(np.append(YS - 0.01, YS[-1] + 0.01), np.append(XS - 0.01, XS[-1] + 0.01), shade,
                               cmap='Blues', vmin=0, vmax=80, edgecolors='white', linewidth=0.3)
        axis.add_patch(Rectangle((-0.225, 0.2), 0.45, 0.2, color='#d9d9d9'))
        axis.text(0, 0.30, 'chassis', ha='center', color='#444444')
        pan = mount.origin[:2] + reach.FORWARD[:2, :2] @ STUDY.arm.joint_position[0, :2]
        axis.plot(pan[1], pan[0], 'o', color='#222222')
        axis.annotate('arm', (pan[1], pan[0]), (8, -14), textcoords='offset points')
        side, i, j = reach.largest_square(ok)
        corner = (YS[j] - 0.01, XS[i] - 0.01)
        size = side * reach.CELL
        if mount is ARM_MOUNT:
            corner, size = (PICK_ZONE[1][0], PICK_ZONE[0][0]), PICK_ZONE[0][1] - PICK_ZONE[0][0]
        axis.add_patch(Rectangle(corner, size, size, fill=False, edgecolor='#d1495b', linewidth=2.5))
        axis.set_title(f'{mount.name}, {100 * mount.z:.0f} cm high\nred square: {100 * size:.0f} x {100 * size:.0f} cm')
        axis.set_xlim(0.62, -0.38)   # left of the robot on the left of the figure
        axis.set_ylim(0.2, 0.86)
        axis.set_aspect('equal')
        axis.set_xlabel('y, left of the robot [m]')
    axes[0].set_ylabel('x, ahead of the wheel axis [m]')
    figure.colorbar(mesh, ax=axes, shrink=0.7, label='most loaded joint holding 250 g [% of its limit]')
    figure.suptitle('Ground cells where the SO-101 can pick apples of 6, 7.5 and 9 cm from above')
    output = Path('reports/m16_reach.png')
    figure.savefig(output, dpi=110)


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm())
    start(study)
    jobs = [(mount, diameter) for mount in MOUNTS for diameter in DIAMETERS]
    with Pool(6, start, (study,)) as pool:
        found = dict(zip(jobs, pool.map(cell_map, jobs, chunksize=1)))
    maps, worst, results = {}, {}, {'mounts': {}}
    for mount in MOUNTS:
        maps[mount] = np.all([found[mount, d][0] for d in DIAMETERS], axis=0)
        ratios = [found[mount, d][1] / study.arm.effort_limit[:5] for d in DIAMETERS]
        worst[mount] = np.fmax.reduce(ratios)
        side = reach.largest_square(maps[mount])[0]
        results['mounts'][mount.name] = {'height': mount.z, 'cells': int(maps[mount].sum()),
                                         'largest_square_cm': round(100 * side * reach.CELL)}
    zone = np.ix_((XS > PICK_ZONE[0][0]) & (XS < PICK_ZONE[0][1]), (YS > PICK_ZONE[1][0]) & (YS < PICK_ZONE[1][1]))
    results['zone'] = {
        'x': PICK_ZONE[0], 'y': PICK_ZONE[1], 'all_cells_reachable': bool(maps[ARM_MOUNT][zone].all()),
        'peak_torque_percent': dict(zip(so101.JOINTS, (100 * worst[ARM_MOUNT][zone].max((0, 1))).round(1).tolist())),
        'effort_limit_nm': float(study.arm.effort_limit[0])}
    results['basket'] = basket_drop(study)
    results['stowed'] = stowed_pose(study)
    draw(maps, worst)
    Path('logs').mkdir(exist_ok=True)
    text = json.dumps(results, indent=2)
    Path('logs/m16_reach.json').write_text(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
