"""M16: the whole SO-101 on its mount picks 250 g apples from the ground, in Newton. Joint torques are measured.

A scripted motion, not a policy: go down around the apple, close the jaw, lift it 10 cm, hold it 2 s. One world
per ground position, apple size and friction, all in parallel on the GPU.

    env -u PYTHONPATH .venv/bin/python scripts/m16_lift.py [--view]
"""

import argparse
import itertools
import json
from multiprocessing import get_context
from pathlib import Path
import sys
import time as clock

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

import newton  # noqa: E402
import warp as wp  # noqa: E402

from applepic_learning import chassis, reach, so101  # noqa: E402
from applepic_learning.mount import ARM_MOUNT, BASKET, PICK_ZONE  # noqa: E402
from m16_grip import APPLE_MASS, GROUND_FRICTION, JAW_TORQUE, contact_config, set_contact_model, smooth  # noqa: E402

DIAMETERS = (0.060, 0.075, 0.090)
FRICTIONS = (0.6, 0.8, 1.0)
RATE = 480
FRAME_STEPS = 8                                # physics steps per control update: 60 Hz
DOWN, CLOSE, LIFT, HOLD = 2.0, 3.5, 2.0, 2.0   # s
OPEN_JAW = {0.060: 65, 0.075: 72, 0.090: 80}   # degrees, opening used to go down around the apple


def solve(arm, q, target, diameter):
    """Joints (n, 6) bringing the grip point to `target` (n, 3, arm frame), gripper kept close to its tilt in `q`."""
    grip = reach.grip_point(diameter)
    axis = arm.forward(q)[1][:, 5, :, 2]
    q = q.copy()

    def error(joints):
        position, rotation = arm.forward(joints)
        point = position[:, 5] + rotation[:, 5] @ grip
        return np.concatenate([point - target, 0.05 * (rotation[:, 5, :, 2] - axis)], axis=1)

    for _ in range(30):
        residual = error(q)
        jacobian = np.stack([(error(q + 1e-5 * unit) - residual) / 1e-5 for unit in np.eye(6)[:5]], axis=-1)
        normal = jacobian.swapaxes(1, 2) @ jacobian + 1e-7 * np.eye(5)
        step = np.linalg.solve(normal, (jacobian.swapaxes(1, 2) @ residual[..., None]))[..., 0]
        q[:, :5] -= np.clip(step, -0.2, 0.2)
    return q, np.linalg.norm(error(q)[:, :3], axis=1)


def grasp_pose(study, cell, diameter, jaw_deg=None):
    """Collision-free pose around an apple at `cell`, whose motion to 10 cm above also stays collision-free."""
    jaw = np.radians(OPEN_JAW[diameter] if jaw_deg is None else jaw_deg)
    q, radius, bearing, torque = study.table(ARM_MOUNT, diameter, 0.0)
    pan = ARM_MOUNT.origin[:2] + reach.FORWARD[:2, :2] @ study.arm.joint_position[0, :2]
    offset = reach.FORWARD[:2, :2].T @ (np.asarray(cell) - pan)
    near = np.abs(radius - np.hypot(*offset)) < reach.CELL / 2
    q, torque = q[near].copy(), torque[near]
    turn = (np.arctan2(offset[1], offset[0]) - bearing[near] + np.pi) % (2 * np.pi) - np.pi
    q[:, 0], q[:, 5] = study.pan_sign * turn, jaw
    q = q[np.random.default_rng(0).permutation(len(q))[:400]]
    ground = np.array([*offset, diameter / 2 - ARM_MOUNT.origin[2]])
    ground[:2] += study.arm.joint_position[0, :2]
    poses, usable = [], np.ones(len(q), bool)
    for lift in np.linspace(0, reach.HOLD_HEIGHT, 6):
        q, miss = solve(study.arm, q, np.tile(ground + [0, 0, lift], (len(q), 1)), diameter)
        usable &= (miss < 1e-3) & ((q > study.arm.lower + 0.03) & (q < study.arm.upper - 0.03)).all(1)
        usable &= ~study.collides(ARM_MOUNT, q, diameter, (BASKET,))
        poses.append(q)
    poses = np.stack(poses, axis=1)   # (configurations, heights, joints)
    if not usable.any():
        return None
    # The pose with the most room before a joint stop, over the whole lift.
    room = np.minimum(poses - study.arm.lower, study.arm.upper - poses)[..., :5].min((1, 2))
    return poses[np.argmax(np.where(usable, room, -1))]


def start_planner():
    global PLANNER
    wp.config.quiet = True
    wp.set_device('cpu')
    PLANNER = reach.ReachStudy(so101.load_arm())


def plan_job(job):
    return grasp_pose(PLANNER, *job)


def add_robot(builder):
    """Static chassis, for the contacts and the viewer."""
    for low, high in (*chassis.BOXES.values(), BASKET):
        low, high = np.array(low), np.array(high)
        builder.add_shape_box(-1, xform=wp.transform(wp.vec3(*(low + high) / 2), wp.quat_identity()),
                              hx=(high - low)[0] / 2, hy=(high - low)[1] / 2, hz=(high - low)[2] / 2,
                              cfg=contact_config(0.5), color=(0.95, 0.6, 0.2))


def make_world(template, cell, diameter, friction, start):
    builder = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
    quarter_turn = wp.quat_from_axis_angle(wp.vec3(0, 0, 1), np.pi / 2)
    builder.add_builder(template, xform=wp.transform(wp.vec3(*ARM_MOUNT.origin), quarter_turn))
    for shape in range(builder.shape_count):
        # Only the gripper and the jaw collide, as in the tutorial; the poses were checked for the other links.
        link = so101.LINKS[builder.shape_body[shape]]
        if link not in ('gripper', 'moving_jaw_so101_v1'):
            builder.shape_flags[shape] &= ~int(newton.ShapeFlags.COLLIDE_SHAPES)
        builder.shape_material_mu[shape] = friction
        builder.shape_material_ke[shape], builder.shape_material_kd[shape] = 1.57e5, 1.12e3
    builder.joint_effort_limit[-1] = JAW_TORQUE
    builder.joint_q[-6:] = start.tolist()
    config = contact_config(friction)
    radius = diameter / 2
    config.density = APPLE_MASS / (4 / 3 * np.pi * radius**3)
    apple = builder.add_body(xform=wp.transform(wp.vec3(cell[0], cell[1], radius), wp.quat_identity()))
    builder.add_shape_sphere(apple, radius=radius, cfg=config, color=(0.8, 0.1, 0.1))
    add_robot(builder)
    set_contact_model(builder)
    return builder


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--view', action='store_true', help='show three picks at real speed in a window')
    parser.add_argument('--output', type=Path, default=Path('logs/m16_lift.json'))
    args = parser.parse_args()
    wp.config.quiet = True

    template = so101.make_builder()
    arm = so101.Arm.from_builder(template)
    axes = [np.linspace(low + 0.01, high - 0.01, 5) for low, high in PICK_ZONE]
    cases = list(itertools.product(itertools.product(*axes), DIAMETERS, FRICTIONS))
    if args.view:
        cases = [case for case in cases if case[1] == 0.075 and case[2] == 0.8][2::10]
    jobs = list(dict.fromkeys(case[:2] for case in cases))
    with get_context('spawn').Pool(min(5, len(jobs)), start_planner) as pool:
        known = dict(zip(jobs, pool.map(plan_job, jobs, chunksize=1)))
    plans, kept, skipped = [], [], []
    for cell, diameter, friction in cases:
        (skipped if known[cell, diameter] is None else kept).append((cell, diameter, friction))
        if known[cell, diameter] is not None:
            plans.append(known[cell, diameter])
    plans = np.array(plans)                     # (worlds, heights, joints), from the ground up
    count = len(kept)
    print(f'{count} worlds, {len(skipped)} without a collision-free scripted motion', flush=True)

    scene = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(scene)
    for (cell, diameter, friction), plan in zip(kept, plans):
        scene.add_world(make_world(template, cell, diameter, friction, plan[-1]))
    ground = scene.add_ground_plane(cfg=contact_config(GROUND_FRICTION))
    set_contact_model(scene)
    scene.custom_attributes['mujoco:geom_priority'].values = {ground: 1}
    model = scene.finalize()
    solver = newton.solvers.SolverMuJoCo(
        model, solver='newton', integrator='implicitfast', cone='elliptic', impratio=10.0, iterations=50,
        ls_iterations=50, use_mujoco_contacts=False, njmax=300, nconmax=100)
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    states = [model.state(), model.state()]
    newton.eval_fk(model, model.joint_q, model.joint_qd, states[0])
    control = model.control()
    coordinates = model.joint_q.numpy().reshape(count, -1).shape[1]
    velocities = model.joint_qd.numpy().reshape(count, -1).shape[1]
    first_q, first_v = coordinates - 7 - 6, velocities - 6 - 6
    gain = model.joint_target_ke.numpy().reshape(count, -1)[:, first_v:first_v + 6]
    damping = model.joint_target_kd.numpy().reshape(count, -1)[:, first_v:first_v + 6]
    limit = model.joint_effort_limit.numpy().reshape(count, -1)[:, first_v:first_v + 6]
    target = control.joint_target_q.numpy().reshape(count, -1)

    def advance():
        for index in range(FRAME_STEPS):
            a, b = states[index % 2], states[1 - index % 2]
            a.clear_forces()
            pipeline.collide(a, contacts)
            solver.step(a, b, control, contacts, 1 / RATE)

    with wp.ScopedCapture() as capture:
        advance()
    viewer = None
    if args.view:
        viewer = newton.viewer.ViewerGL()
        viewer.set_model(model)
        viewer.set_world_offsets((0.0, 1.2, 0.0))
        viewer.set_camera(pos=wp.vec3(2.4, 1.2, 1.0), pitch=-20.0, yaw=205.0)

    loads = np.array([reach.grip_point(diameter) for _, diameter, _ in kept])
    held_from = DOWN + CLOSE + LIFT
    torques, lifting, heights = [], [], []
    levels = np.linspace(0, 1, plans.shape[1])
    began = clock.time()
    for frame in range(int((held_from + HOLD) * RATE / FRAME_STEPS)):
        time = frame * FRAME_STEPS / RATE
        height = 1 - smooth(time / DOWN) if time < DOWN else smooth((time - DOWN - CLOSE) / LIFT)
        upper = min(np.searchsorted(levels, height, side='left').clip(1), len(levels) - 1)
        share = (height - levels[upper - 1]) / (levels[upper] - levels[upper - 1])
        wanted = plans[:, upper - 1] + share * (plans[:, upper] - plans[:, upper - 1])
        carrying = time > DOWN + CLOSE
        # The position drives sag under load: shift the targets by the known weight, as a policy would learn to.
        weight = np.array([arm.gravity_torque(q, APPLE_MASS if carrying else 0.0, load)
                           for q, load in zip(wanted, loads)])
        command = wanted.copy()
        command[:, :5] += weight / gain[:, :5]
        if time >= DOWN:
            command[:, 5] = arm.lower[5]
        target[:, first_q:first_q + 6] = command
        control.joint_target_q.assign(target.reshape(-1))
        wp.capture_launch(capture.graph)
        if viewer is not None:
            viewer.begin_frame(time)
            viewer.log_state(states[0])
            viewer.end_frame()
            clock.sleep(max(0.0, began + time - clock.time()))
        if time > DOWN + CLOSE:
            q = states[0].joint_q.numpy().reshape(count, -1)
            v = states[0].joint_qd.numpy().reshape(count, -1)
            effort = gain * (command - q[:, first_q:first_q + 6]) - damping * v[:, first_v:first_v + 6]
            effort = np.abs(np.clip(effort, -limit, limit))
            if time >= held_from + 0.5:
                torques.append(effort)
                heights.append(q[:, -5].copy())
            else:
                lifting.append(effort)
    if viewer is not None:
        viewer.close()
        return
    torque_hold, torque_lift = np.max(torques, axis=0), np.max(lifting, axis=0)
    heights = np.array(heights)
    radii = np.array([diameter / 2 for _, diameter, _ in kept])
    held = (heights.min(0) - radii > 0.07) & (np.ptp(heights, axis=0) < 0.01)
    asset_limit = arm.effort_limit
    results = {'worlds': count, 'without_scripted_motion': [list(map(float, (*c, d))) for c, d, _ in skipped[::len(FRICTIONS)]],
               'held': int(held.sum()), 'by_size_and_friction': {},
               'hold_peak_percent': dict(zip(so101.JOINTS, (100 * torque_hold[held].max(0) / asset_limit).round(1).tolist())),
               'lift_peak_percent': dict(zip(so101.JOINTS, (100 * torque_lift[held].max(0) / asset_limit).round(1).tolist()))}
    for diameter, friction in itertools.product(DIAMETERS, FRICTIONS):
        chosen = np.array([case[1:] == (diameter, friction) for case in kept])
        results['by_size_and_friction'][f'{1000 * diameter:.0f} mm, friction {friction}'] = \
            f'{int(held[chosen].sum())}/{int(chosen.sum())}'
    print('90 mm apples, H = held, by x (up = far) and y (left = left of the robot):')
    for friction in FRICTIONS:
        print(f'friction {friction}')
        for x in axes[0][::-1]:
            row = [held[kept.index(((x, y), 0.090, friction))] if ((x, y), 0.090, friction) in kept else None
                   for y in axes[1][::-1]]
            print(f'  {x:.2f} ' + ''.join({True: 'H', False: '.', None: '-'}[None if v is None else bool(v)] for v in row))
    tilt = np.degrees(np.arccos(np.clip(arm.forward(plans[:, 0])[1][:, 5, 2, 2], -1, 1)))
    results['cases'] = [{'x': float(c[0]), 'y': float(c[1]), 'diameter': d, 'friction': f, 'held': bool(h),
                         'tilt_deg': round(float(t), 1), 'roll_deg': round(float(np.degrees(p[0, 4])), 1),
                         'rise_m': round(float(z.min() - d / 2), 4)}
                        for (c, d, f), h, t, p, z in zip(kept, held, tilt, plans, heights.T)]
    text = json.dumps(results, indent=2)
    args.output.parent.mkdir(exist_ok=True)
    args.output.write_text(text + '\n')
    print(json.dumps({key: value for key, value in results.items() if key != 'cases'}, indent=2))


if __name__ == '__main__':
    main()
