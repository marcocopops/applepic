"""R2: record picks made by a scripted arm on the robot of D35; training starts from the middle of them.

For each apple size, filling of the crate and ground position: plan a collision-free pick on the CPU (scripts/crate_arm.py: reach,
grasp, lift, carry to the drop point, release, fold), play it in the training environment, and keep snapshots of the picks that end
with the apple in the crate and the arm folded. Also a proof that the task is feasible with the action limits of the policy.

    env -u PYTHONPATH OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/r2_resets.py --plan       # CPU, in parts
    env -u PYTHONPATH .venv/bin/python scripts/r2_resets.py --visualizer none                                     # GPU, plays them

`--plan` writes `logs/r2_plans.json`; the second command writes `logs/r2_resets.pt`.
"""

import argparse
import json
from multiprocessing import get_context
from pathlib import Path
import sys
import time as clock

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).parent))

from applepic_learning import layout, reach, so101  # noqa: E402
from applepic_learning.pick_apple import constants as c  # noqa: E402

PLANS = c.RESETS.parent / 'r2_plans.json'
SPEED = np.array([0.65, 0.85, 1.0, 0.55, 0.8, 0.45])      # rad/s, below what the action limits allow
LINKS = ('upper_arm', 'lower_arm', 'wrist', 'gripper', 'moving_jaw_so101_v1')
POINTS = 24                                # per link, to detect the arm going through the robot


def start_planner():
    import warp as wp
    wp.config.quiet = True
    wp.set_device('cpu')
    import crate_arm
    import robot_layout
    crate_arm.SIZES = c.DIAMETERS
    robot_layout.start(reach.ReachStudy(so101.load_arm(), step_deg=4.0))


def plan(job):
    """Joint paths of one pick (see crate_arm.py), or None."""
    import crate_arm
    size, pile, (x, y), seed = job
    others, drop = c.filling(0, size, pile)
    diameter = c.DIAMETERS[size]
    request = {'take': [x, y, diameter / 2 + 0.002, diameter], 'others': others[others[:, 2] > 0].tolist(), 'to': [drop.tolist()],
               'start': list(c.STOWED), 'folded': list(c.STOWED)}
    return crate_arm.transfer((request, seed))


def make_plans(positions, processes):
    began, rng = clock.time(), np.random.default_rng(3)
    low, high = np.array(c.PICK_ZONE).T
    jobs = [(size, pile, tuple(rng.uniform(low, high)), k) for k in range(positions) for pile in range(c.PILE_COUNT)
            for size in range(len(c.DIAMETERS))]
    rows = []
    with get_context('spawn').Pool(processes, start_planner) as pool:
        for job, found in zip(jobs, pool.imap(plan, jobs, chunksize=2)):
            rows.append({'size': job[0], 'pile': job[1], 'xy': job[2], 'plan': found})
            if len(rows) % 100 == 0:
                print(len(rows), sum(r['plan'] is not None for r in rows), f'{clock.time() - began:.0f} s', flush=True)
    PLANS.write_text(json.dumps(rows))
    print(f'planned {sum(r["plan"] is not None for r in rows)}/{len(rows)} picks in {clock.time() - began:.0f} s')


def schedule(plan, step):
    """Joint positions, phase and whether the jaw squeezes, every `step` seconds."""
    go, carry, home = plan['go'], plan['carry'], plan['home']
    moves = [('reach', q, False, 0.0) for q in (*go[1:], plan['down'])] + [('grasp', plan['down'], True, 2.0), ('lift', plan['up'], True, 0.0)]
    moves += [('carry', q, True, 0.0) for q in carry[1:]] + [('release', carry[-1], True, 0.4), ('release', home[0], False, 0.0)]
    moves += [('fold', q, False, 0.0) for q in home[1:]] + [('fold', home[-1], False, 1.0)]
    poses, phases, squeezes, last = [], [], [], np.array(c.STOWED)
    for phase, goal, squeeze, pause in moves:
        goal = np.array(goal)
        change = np.abs(goal - last)[:5 if squeeze else 6] / SPEED[:5 if squeeze else 6]
        seconds = pause or max(0.6, 1.6 * change.max())
        x = np.arange(1, int(seconds / step) + 1) * step / seconds
        s = x**3 * (10 - 15 * x + 6 * x * x)
        poses.append(last + s[:, None] * (goal - last))
        phases += [c.PHASES.index(phase)] * len(x)
        squeezes += [squeeze] * len(x)
        last = goal
    return np.concatenate(poses), np.array(phases), np.array(squeezes)


def spread(cloud, count):
    """`count` points of a cloud, far from each other."""
    chosen = [int(np.argmax(np.linalg.norm(cloud - cloud.mean(0), axis=1)))]
    while len(chosen) < count:
        chosen.append(int(np.argmax(np.min([np.linalg.norm(cloud - cloud[i], axis=1) for i in chosen], axis=0))))
    return cloud[chosen]


def collision_model():
    """Points of the links and of the wrist camera, and the boxes they must stay out of, in the robot frame."""
    points = reach.surface_points(so101.load_arm())
    clouds = [spread(points[name], POINTS) for name in LINKS] + [spread(layout.wrist_camera_points(), POINTS)]
    corners = [*c.CHOSEN.boxes(tray=False), c.HEAD]
    base = points['base'] + np.array(c.ARM_ORIGIN)
    corners.append((base.min(0), base.max(0)))
    middle = [(np.array(a) + np.array(b)) / 2 for a, b in corners]
    half = [(np.array(b, float) - np.array(a)) / 2 for a, b in corners]
    turn = [np.eye(3)] * len(corners)
    boards = [((np.array(a) + np.array(b)) / 2, np.eye(3), (np.array(b) - np.array(a)) / 2) for a, b in c.PANELS] + list(c.GUIDES)
    for place, rotation, size in boards:
        middle.append(c.CRATE_ORIGIN + c.CRATE_TURN @ place)
        turn.append(c.CRATE_TURN @ rotation)
        half.append(size)
    half = np.array(half)
    half = np.where(half < 0.01, half + 0.002, half - 0.005)       # thin boards would otherwise vanish
    applies = np.ones((len(clouds), len(middle)), bool)
    applies[3:5, len(corners):] = False    # the gripper and the jaw really collide with the crate
    applies[:2, len(corners) - 1] = False  # upper and lower arm turn next to their own base
    return {'link_names': [*LINKS, 'gripper'], 'point_names': [*LINKS, 'wrist_camera'],
            'link_points': torch.tensor(np.array(clouds), dtype=torch.float32),
            'box_middle': torch.tensor(np.array(middle), dtype=torch.float32),
            'box_turn': torch.tensor(np.array(turn), dtype=torch.float32),
            'box_half': torch.tensor(half, dtype=torch.float32), 'box_applies': torch.tensor(applies)}


EMPTY = {name: torch.zeros(0, *shape) for name, shape in (
    ('joints', (6,)), ('target', (6,)), ('apple', (3,)), ('size', ()), ('pile', ()), ('phase', ()))}


def main():
    from isaaclab.app import add_launcher_args, launch_simulation

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--plan', action='store_true')
    parser.add_argument('--positions', type=int, default=3, help='ground positions per apple size and filling')
    parser.add_argument('--processes', type=int, default=12)
    parser.add_argument('--output', type=Path, default=c.RESETS)
    add_launcher_args(parser)
    args = parser.parse_args()
    if args.plan:
        return make_plans(args.positions, args.processes)

    began = clock.time()
    rows = json.loads(PLANS.read_text())
    model = collision_model()
    torch.save({**model, **EMPTY}, args.output)
    # World i holds apple size i modulo 7 and filling i // 7 modulo 60: the order of the jobs of `make_plans`.
    count = len(rows)
    sizes = len(c.DIAMETERS)
    assert all(r['size'] == i % sizes and r['pile'] == i // sizes % c.PILE_COUNT for i, r in enumerate(rows))
    planned = np.array([r['plan'] is not None for r in rows])

    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import mdp
    from applepic_learning.pick_apple.env_cfg import PickAppleEnvCfg

    cfg = PickAppleEnvCfg()
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = count, args.device or 'cuda:0', 5
    cfg.rewards = cfg.terminations = None
    cfg.events.pick.params.update(recorded_share=0.0, look_share=0.0, joint_noise=0.0)
    step = cfg.sim.dt * cfg.decimation
    moves = [schedule(r['plan'], step) if r['plan'] else (np.tile(c.STOWED, (2, 1)), np.zeros(2, int), np.zeros(2, bool)) for r in rows]
    frames = max(len(p) for p, _, _ in moves)

    def padded(values):
        return np.stack([np.concatenate([v, np.repeat(v[-1:], frames - len(v), axis=0)]) for v in values], axis=1)

    poses, phases, squeezes = (padded([m[k] for m in moves]) for k in range(3))
    lengths = np.array([len(p) for p, _, _ in moves])
    arm = so101.load_arm()
    grips = np.array([reach.grip_point(c.DIAMETERS[r['size']]) for r in rows])
    with launch_simulation(cfg, args):
        env = ManagerBasedRLEnv(cfg)
        env.reset()
        t = mdp.task(env)

        def tensor(value):
            return torch.as_tensor(np.asarray(value), dtype=torch.float32, device=env.device)

        ids = torch.arange(count, device=env.device)
        xy = tensor([r['xy'] for r in rows])
        height = c.rest_height(xy, t.radius, t.bumps, torch)[:, None] + 0.001
        stowed = tensor(np.tile(c.STOWED, (count, 1)))
        mdp.write_state(env, ids, stowed, stowed, torch.cat((xy, height), dim=-1))
        t.restore(ids, torch.zeros(count, dtype=torch.long, device=env.device))

        # Torque that holds the arm, with and without the apple, computed once.
        weight = np.array([[arm.gravity_torque(q, 0.0, grip) for q in path] for path, grip in zip(poses.swapaxes(0, 1)[:, ::6], grips)])
        loaded = np.array([[arm.gravity_torque(q, 0.185, grip) for q in path] for path, grip in zip(poses.swapaxes(0, 1)[:, ::6], grips)])
        stiffness = tensor(arm.stiffness)
        scale = tensor(list(c.ACTION_SCALE.values()))
        snapshots, hit = [], torch.zeros_like(t.hit)
        first_hit = torch.full((count,), -1, device=env.device)
        for frame in range(frames):
            squeeze = torch.as_tensor(squeezes[frame], device=env.device)
            phase = torch.as_tensor(phases[frame], device=env.device)
            carries = squeeze & (phase >= c.PHASES.index('lift'))
            torque = torch.where(carries[:, None], tensor(loaded[:, frame // 6]), tensor(weight[:, frame // 6]))
            offset = 2.5 * (tensor(poses[frame]) - t.joint_pos())
            offset[:, :5] += torque / stiffness[:5]
            offset[:, 5] = torch.where(squeeze, -1.0, offset[:, 5])
            env.step((offset / scale).clamp(-1.0, 1.0))
            t.update()
            first_hit = torch.where(t.hit & ~hit, phase, first_hit)
            hit |= t.hit
            if frame % 4 == 0:
                live = torch.as_tensor(frame < lengths, device=env.device)
                snapshots.append((torch.where(live, phase, -1), t.joint_pos().clone(), mdp.joint_target(env).clone(),
                                  t.apple_position().clone(), t.flags().clone()))
        planned = torch.as_tensor(planned, device=env.device)
        won = t.success & ~hit & planned
        flags = t.flags().float()[planned].mean(0).tolist()
        expected = torch.tensor([(0, 0, 0), (0, 0, 0), (0, 0, 0), (1, 0, 0), (1, 1, 0), (1, 1, 0), (1, 1, 1), (0, 0, 0)],
                                dtype=torch.bool, device=env.device)       # last: phase -1
        rows = {name: [] for name in EMPTY}
        for phase, joints, target, apple, state in snapshots:
            good = won & (phase > 0) & (state == expected[phase]).all(-1)
            for name, value in (('joints', joints), ('target', target), ('apple', apple), ('size', ids % sizes),
                                ('pile', ids // sizes % c.PILE_COUNT), ('phase', phase)):
                rows[name].append(value[good].cpu())
        others = torch.arange(count, device=env.device) // sizes % c.PILE_COUNT % (c.OTHERS + 1)
        report = {'plans': int(planned.sum()), 'asked': count, 'longest_s': round(frames * step, 1),
                  'scripted_success': round(won[planned].float().mean().item(), 3),
                  'by_diameter_mm': {f'{1000 * d:.0f}': round(won[planned & (ids % sizes == i)].float().mean().item(), 3)
                                     for i, d in enumerate(c.DIAMETERS)},
                  'by_apples_in_crate': {k: round(won[planned & (others == k)].float().mean().item(), 3) for k in range(c.OTHERS + 1)},
                  'grasped_lifted_in_crate': [round(v, 3) for v in flags],
                  'arm_hits_robot': round(hit[planned].float().mean().item(), 3),
                  'hits_by_phase': {name: int((first_hit[planned] == i).sum()) for i, name in enumerate(c.PHASES)},
                  'final_fold_error_rad': [round(v, 3) for v in t.fold_error()[planned].amax(0).tolist()]}
        env.close()
    data = {name: torch.cat(value) for name, value in rows.items()}
    report['rows_by_phase'] = {name: int((data['phase'] == i).sum()) for i, name in enumerate(c.PHASES)}
    report['combinations'] = int((data['size'] * c.PILE_COUNT + data['pile']).unique().numel())
    torch.save({**model, **data}, args.output)
    report['seconds'] = round(clock.time() - began)
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
