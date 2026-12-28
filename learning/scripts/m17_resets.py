"""M17: record picks made by a scripted arm; training starts from the middle of them.

For each apple size and ground position: plan a collision-free pick on the CPU (reach, grasp, lift, carry, release,
fold), play it in the training environment, and keep snapshots of the picks that end with the apple in the basket
and the arm folded. Also a proof that the task is feasible with the action limits of the policy.

    env -u PYTHONPATH .venv/bin/python scripts/m17_resets.py [--positions 60] [--visualizer newton_gl]

Writes `logs/m17_resets.pt`.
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

from applepic_learning import chassis, reach, so101  # noqa: E402
from applepic_learning.mount import ARM_MOUNT, BASKET, PICK_ZONE  # noqa: E402
from applepic_learning.pick_apple import constants as c  # noqa: E402

OPEN_JAW = {0.060: 65, 0.065: 67, 0.070: 70, 0.075: 72, 0.080: 75, 0.085: 78, 0.090: 80}   # degrees, as in M16
STEPS = (('reach', 4.0), ('reach', 1.7), ('grasp', 2.5), ('lift', 1.5), ('carry', 3.0), ('release', 0.5),
         ('release', 1.8),
         ('fold', 2.5), ('fold', 4.0), ('fold', 1.0))
# Seconds. Reach is above then down. Release waits above the basket, then opens the jaw. Fold goes back above the ground first: straight from the basket to the
# stowed pose, the gripper would hit the camera.
LINKS = ('upper_arm', 'lower_arm', 'wrist', 'gripper', 'moving_jaw_so101_v1')
POINTS = 24                                # per link, to detect the arm going through the robot
RELEASE_JAW = 95                           # degrees
PLANNER = None


def line(start, end, count=16):
    return start + np.linspace(0, 1, count)[:, None] * (end - start)


def free(study, path, diameter):
    return not study.collides(ARM_MOUNT, path, diameter, (BASKET,)).any()


def start_planner():
    global PLANNER
    import warp as wp
    wp.config.quiet = True
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm())
    PLANNER = study, drop_poses(study)


def drop_poses(study, wanted=24):
    """Collision-free poses holding any apple size near the drop point, gripper roughly down."""
    q = np.random.default_rng(0).uniform(study.arm.lower + 0.08, study.arm.upper - 0.08, (600_000, 6))
    kept = []
    for chunk in np.array_split(q, 30):
        ok = np.ones(len(chunk), bool)
        position, rotation = study.arm.forward(chunk)
        for diameter in (c.DIAMETERS[0], c.DIAMETERS[-1]):
            apple = (position[:, 5] + rotation[:, 5] @ reach.grip_point(diameter)) @ reach.FORWARD.T
            apple += ARM_MOUNT.origin
            ok &= (np.abs(apple - c.DROP_POINT) < (0.04, 0.04, 0.03)).all(1)
        chunk = chunk[ok & (rotation[:, 5, 2, 2] > 0.3)].copy()
        for jaw in (50, 90):
            chunk[:, 5] = np.radians(jaw)
            chunk = chunk[~study.collides(ARM_MOUNT, chunk, 0.090 if jaw == 50 else 0.01, (BASKET,))]
        kept.append(chunk)
    return np.concatenate(kept)[:wanted]


def plan(job):
    """Joint waypoints (above, down x 6, dropped) of one pick, or None."""
    from m16_lift import grasp_pose
    study, drops = PLANNER
    cell, diameter = job
    lift = grasp_pose(study, cell, diameter, OPEN_JAW[diameter])
    if lift is None:
        return None
    above, stowed = lift[-1], np.array(c.STOWED)
    if not free(study, line(stowed, above), 0.01):
        return None
    holding = above.copy()
    holding[5] = np.radians(50)
    for drop in drops[np.argsort(np.abs(drops - holding)[:, :5].max(1))]:
        drop = drop.copy()
        drop[5] = holding[5]
        opened, back = drop.copy(), above.copy()
        opened[5] = back[5] = np.radians(RELEASE_JAW)
        if free(study, line(holding, drop), diameter) and free(study, line(opened, back), 0.01) \
                and free(study, line(back, stowed), 0.01):
            return np.concatenate([lift, drop[None]])
    return None


def collision_model(study):
    """Points of the links and the boxes they must stay out of, in the robot frame."""
    points = []
    for name in LINKS:
        cloud = study.points[name]
        chosen = [int(np.argmax(np.linalg.norm(cloud - cloud.mean(0), axis=1)))]
        while len(chosen) < POINTS:   # farthest point sampling
            chosen.append(int(np.argmax(np.min([np.linalg.norm(cloud - cloud[i], axis=1) for i in chosen], axis=0))))
        points.append(cloud[chosen])
    base = study.points['base'] @ reach.FORWARD.T + ARM_MOUNT.origin
    boxes = [*chassis.BOXES.values(), BASKET, (base.min(0), base.max(0))]
    applies = np.ones((len(LINKS), len(boxes)), bool)
    applies[3:, -2] = False           # the gripper really collides with the basket
    applies[:2, -1] = False           # upper and lower arm turn next to their own base
    return {'link_names': list(LINKS), 'link_points': torch.tensor(np.array(points), dtype=torch.float32),
            'boxes': torch.tensor(np.array(boxes, float), dtype=torch.float32), 'box_applies': torch.tensor(applies)}


def smooth(x):
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10 - 15 * x + 6 * x * x)


def wanted_pose(plans, time):
    """Schedule: joint positions (n, 6) at `time`, the index of the movement and whether the jaw squeezes."""
    index, start = 0, 0.0
    while index < len(STEPS) - 1 and time >= start + STEPS[index][1]:
        start += STEPS[index][1]
        index += 1
    s = float(smooth((time - start) / (0.85 * STEPS[index][1])))
    down, above, drop = plans[:, 0], plans[:, 5], plans[:, 6]
    stowed = np.tile(np.array(c.STOWED), (len(plans), 1))

    def height(fraction):
        x = fraction * 5
        i = min(int(x), 4)
        return plans[:, i] + (x - i) * (plans[:, i + 1] - plans[:, i])

    dropped = drop.copy()
    back = above.copy()
    dropped[:, 5] = back[:, 5] = np.radians(RELEASE_JAW)
    pose = [lambda: stowed + s * (above - stowed), lambda: height(1 - s), lambda: down, lambda: height(s),
            lambda: above + s * (drop - above), lambda: drop, lambda: drop + s * (dropped - drop),
            lambda: dropped + s * (back - dropped), lambda: back + s * (stowed - back), lambda: stowed][index]()
    return pose, index, 2 <= index <= 5


def main():
    from isaaclab.app import add_launcher_args, launch_simulation

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--positions', type=int, default=60, help='ground positions per apple size')
    parser.add_argument('--repeats', type=int, default=3, help='worlds per plan: other mass, friction and ground')
    parser.add_argument('--output', type=Path, default=c.RESETS)
    add_launcher_args(parser)
    args = parser.parse_args()

    began = clock.time()
    rng = np.random.default_rng(3)
    low, high = np.array(PICK_ZONE).T
    jobs = [(tuple(rng.uniform(low, high)), d) for _ in range(args.positions) for d in c.DIAMETERS]
    with get_context('spawn').Pool(6, start_planner) as pool:
        plans = pool.map(plan, jobs, chunksize=4)
    found = [p is not None for p in plans]
    print(f'planned {sum(found)}/{len(jobs)} picks in {clock.time() - began:.0f} s', flush=True)

    import warp as wp
    wp.set_device('cpu')
    study = reach.ReachStudy(so101.load_arm(), step_deg=8)
    arm = study.arm
    model = collision_model(study)
    wp.set_device('cuda:0')
    torch.save({**model, **{name: torch.zeros(0, *shape) for name, shape in (
        ('joints', (6,)), ('target', (6,)), ('apple', (3,)), ('size', ()), ('phase', ()))}}, args.output)

    # World i holds apple size i modulo 7: give it a plan for that size.
    sizes = len(c.DIAMETERS)
    by_size = [[k for k in range(len(jobs)) if k % sizes == size and found[k]] for size in range(sizes)]
    if not all(by_size):
        raise SystemExit(f'no plan at all for some sizes: {[len(rows) for rows in by_size]}')
    count = sizes * args.positions * args.repeats
    chosen = [by_size[i % sizes][(i // sizes) % len(by_size[i % sizes])] for i in range(count)]
    path = np.array([plans[k] for k in chosen])
    cells = np.array([jobs[k][0] for k in chosen])
    grips = np.array([reach.grip_point(jobs[k][1]) for k in chosen])

    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import mdp
    from applepic_learning.pick_apple.env_cfg import PickAppleEnvCfg

    cfg = PickAppleEnvCfg()
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = count, args.device or 'cuda:0', 5
    cfg.rewards = cfg.terminations = None
    cfg.events.pick.params.update(recorded_share=0.0, joint_noise=0.0)
    with launch_simulation(cfg, args):
        env = ManagerBasedRLEnv(cfg)
        env.reset()
        t = mdp.task(env)

        def tensor(value):
            return torch.as_tensor(np.asarray(value), dtype=torch.float32, device=env.device)

        ids = torch.arange(count, device=env.device)
        xy = tensor(cells)
        height = c.rest_height(xy, t.radius, t.bumps, torch)[:, None] + 0.001
        stowed = tensor(np.tile(c.STOWED, (count, 1)))
        mdp.write_state(env, ids, stowed, stowed, torch.cat((xy, height), dim=-1))
        t.restore(ids, torch.zeros(count, dtype=torch.long, device=env.device))

        stiffness = tensor(arm.stiffness)
        scale = tensor(list(c.ACTION_SCALE.values()))
        snapshots, saturated, hit = [], torch.zeros(6, device=env.device), torch.zeros_like(t.hit)
        frames = int(sum(seconds for _, seconds in STEPS) / env.step_dt)
        for frame in range(frames):
            pose, index, squeeze = wanted_pose(path, frame * env.step_dt)
            loaded = 0.185 if 3 <= index <= 5 else 0.0
            weight = np.array([arm.gravity_torque(q, loaded, grip) for q, grip in zip(pose, grips)]) \
                if loaded else arm.gravity_torque(pose)
            offset = 2.5 * (tensor(pose) - t.joint_pos())
            offset[:, :5] += tensor(weight) / stiffness[:5]
            if squeeze:
                offset[:, 5] = -1.0
            action = (offset / scale).clamp(-1.0, 1.0)
            saturated += (action[:, :5].abs() >= 1.0).float().mean(0) @ torch.eye(5, 6, device=env.device)
            env.step(action)
            t.update()
            hit |= t.hit
            if frame % 4 == 0:
                snapshots.append((c.PHASES.index(STEPS[index][0]), t.joint_pos().clone(),
                                  mdp.joint_target(env).clone(), t.apple_position().clone(), t.flags().clone()))
        won = t.success & ~hit
        flags = t.flags().float().mean(0).tolist()
        rows = {name: [] for name in ('joints', 'target', 'apple', 'size', 'phase')}
        expected = {1: (0, 0, 0), 2: (0, 0, 0), 3: (1, 0, 0), 4: (1, 1, 0), 5: (1, 1, 0), 6: (1, 1, 1)}
        for phase, joints, target, apple, state in snapshots:
            good = won & (state == torch.tensor(expected[phase], dtype=torch.bool, device=env.device)).all(-1)
            for name, value in (('joints', joints), ('target', target), ('apple', apple), ('size', ids % sizes),
                                ('phase', torch.full_like(ids, phase))):
                rows[name].append(value[good].cpu())
        by_diameter = {f'{1000 * d:.0f}': round(won[ids % sizes == i].float().mean().item(), 3)
                       for i, d in enumerate(c.DIAMETERS)}
        report = {'plans': sum(found), 'asked': len(jobs), 'worlds': count,
                  'scripted_success': round(won.float().mean().item(), 3), 'by_diameter_mm': by_diameter,
                  'grasped_lifted_in_basket': [round(v, 3) for v in flags],
                  'arm_hits_robot': round(hit.float().mean().item(), 3),
                  'final_fold_error_rad': [round(v, 3) for v in t.fold_error().amax(0).tolist()],
                  'time_at_action_limit': [round(v / frames, 3) for v in saturated.tolist()[:5]]}
        env.close()
    data = {name: torch.cat(value) for name, value in rows.items()}
    report['rows_by_phase'] = {name: int((data['phase'] == i).sum()) for i, name in enumerate(c.PHASES)}
    torch.save({**model, **data}, args.output)
    report['seconds'] = round(clock.time() - began)
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
