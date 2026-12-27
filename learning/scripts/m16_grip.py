"""M16: can the SO-101 gripper hold an apple? The gripper alone, pointing down, on a vertical slide.

For each apple size, grip depth, friction and wrist-camera option: close the jaw on an apple resting on the
ground, lift 10 cm, hold 2 s. One Newton world per combination, all in parallel on the GPU.

    env -u PYTHONPATH .venv/bin/python scripts/m16_grip.py [--camera] [--cone pyramidal --rate 240]
"""

import argparse
import itertools
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))

import newton  # noqa: E402
import warp as wp  # noqa: E402

from applepic_learning import so101  # noqa: E402

DIAMETERS = (0.060, 0.070, 0.080, 0.090)
DEPTHS = tuple(np.round(np.arange(-0.070, -0.1151, -0.005), 4))  # apple centre in the gripper frame, z
FRICTIONS = (0.4, 0.6, 0.8, 1.0)
APPLE_MASS = 0.25
GROUND_FRICTION = 0.3
JAW_TORQUE = 1.36     # N m: gripper stiffness (68 N m/rad) x action scale of the tutorial (0.02 rad)
CLOSE, LIFT, HOLD = 4.0, 1.5, 2.0
LIFT_HEIGHT = 0.10


def contact_config(friction):
    """Contact model of the NVIDIA tutorial (stiff contact, sliding friction only)."""
    return newton.ModelBuilder.ShapeConfig(ke=1.57e5, kd=1.12e3, mu=friction, mu_rolling=0.0, mu_torsional=0.0)


def smooth(x):
    """Minimum-jerk ramp from 0 to 1: a ramp at constant speed throws the apple out when it stops."""
    x = np.clip(x, 0.0, 1.0)
    return x**3 * (10 - 15 * x + 6 * x * x)


def set_contact_model(builder):
    # As in the tutorial. Newton 1.9 derives solref from the contact stiffness and damping.
    solimp = (0.7, 0.95, 0.0001, 0.5, 2.0)
    builder.custom_attributes['mujoco:geom_solimp'].values = dict.fromkeys(range(len(builder.shape_body)), solimp)


def rig(arm, diameter, depth, friction, camera):
    builder = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
    config = contact_config(friction)
    config.density = 0.0
    config.collision_group = -1
    radius = diameter / 2
    height = radius - depth
    gripper = builder.add_link(mass=arm.mass[5], com=wp.vec3(*arm.com[5]), inertia=wp.mat33(np.eye(3) * 1e-4))
    jaw = builder.add_link(mass=arm.mass[6], com=wp.vec3(*arm.com[6]), inertia=wp.mat33(np.eye(3) * 1e-5))
    slide = builder.add_joint_prismatic(
        -1, gripper, parent_xform=wp.transform((0, 0, height), wp.quat_identity()), axis=newton.Axis.Z,
        target_ke=20000.0, target_kd=600.0, limit_lower=-1.0, limit_upper=1.0, effort_limit=1000.0,
        actuator_mode=newton.JointTargetMode.POSITION)
    rotation = wp.quat_from_matrix(wp.mat33(arm.joint_rotation[5]))
    hinge = builder.add_joint_revolute(
        gripper, jaw, parent_xform=wp.transform(wp.vec3(*arm.joint_position[5]), rotation), axis=newton.Axis.Z,
        target_ke=68.25, target_kd=2.82, armature=0.0776, friction=0.083, effort_limit=JAW_TORQUE,
        limit_lower=arm.lower[5], limit_upper=arm.upper[5], actuator_mode=newton.JointTargetMode.POSITION)
    builder.add_articulation([slide, hinge])
    for link, body in (('gripper', gripper), ('moving_jaw_so101_v1', jaw)):
        for label, vertices, faces in arm.hulls[link]:
            if label in so101.CAMERA_MOUNT_LABELS and not camera:
                continue
            mesh = newton.Mesh(vertices, faces.reshape(-1), compute_inertia=False)
            builder.add_shape_convex_hull(body, mesh=mesh, cfg=config)
    apple_config = contact_config(friction)
    apple_config.density = APPLE_MASS / (4 / 3 * np.pi * radius**3)
    apple = builder.add_body(xform=wp.transform((so101.FIXED_JAW_X + radius + 0.002, 0, radius), wp.quat_identity()))
    builder.add_shape_sphere(apple, radius=radius, cfg=apple_config, color=(0.8, 0.1, 0.1))
    builder.joint_q[1] = arm.upper[5] - 0.02
    set_contact_model(builder)
    return builder


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path, default=Path('logs/m16_grip.json'))
    parser.add_argument('--cone', default='elliptic', choices=('pyramidal', 'elliptic'), help='friction model')
    parser.add_argument('--impratio', type=float, default=10.0, help='friction to normal constraint stiffness')
    parser.add_argument('--rate', type=int, default=480, help='simulation steps per second')
    parser.add_argument('--camera', action='store_true', help='also test with the wrist camera mount')
    args = parser.parse_args()
    dt = 1 / args.rate
    wp.config.quiet = True

    arm = so101.load_arm()
    cases = []
    for diameter, depth, friction, camera in itertools.product(DIAMETERS, DEPTHS, FRICTIONS, (False, True) if args.camera else (False,)):
        if diameter / 2 - depth + so101.FINGERTIP_Z < 0.003 or depth + diameter / 2 > so101.PALM_Z:
            continue  # fingertips in the ground, or apple inside the palm
        cases.append((diameter, float(depth), friction, camera))
    scene = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(scene)
    for case in cases:
        scene.add_world(rig(arm, *case))
    # Priority: apple on ground uses the ground's friction instead of the larger of the two.
    ground = scene.add_ground_plane(cfg=contact_config(GROUND_FRICTION))
    set_contact_model(scene)
    scene.custom_attributes['mujoco:geom_priority'].values = {ground: 1}
    model = scene.finalize()
    count = len(cases)
    print(f'{count} worlds')

    solver = newton.solvers.SolverMuJoCo(
        model, solver='newton', integrator='implicitfast', cone=args.cone, impratio=args.impratio, iterations=50,
        ls_iterations=50, use_mujoco_contacts=False, njmax=300, nconmax=100)
    pipeline = newton.CollisionPipeline(model)
    contacts = pipeline.contacts()
    states = [model.state(), model.state()]
    newton.eval_fk(model, model.joint_q, model.joint_qd, states[0])
    control = model.control()
    target = control.joint_target_q.numpy().reshape(count, -1)
    target[:, 1] = arm.lower[5]

    def two_steps():
        for a, b in ((0, 1), (1, 0)):
            states[a].clear_forces()
            pipeline.collide(states[a], contacts)
            solver.step(states[a], states[b], control, contacts, dt)

    with wp.ScopedCapture() as capture:
        two_steps()

    grip_angle = None
    for step in range(int((CLOSE + LIFT + HOLD) / (2 * dt))):
        time = step * 2 * dt
        target[:, 0] = LIFT_HEIGHT * smooth((time - CLOSE) / LIFT)
        control.joint_target_q.assign(target.reshape(-1))
        wp.capture_launch(capture.graph)
        if grip_angle is None and time >= CLOSE - 0.05:
            grip_angle = states[0].joint_q.numpy().reshape(count, -1)[:, 1]
    q = states[0].joint_q.numpy().reshape(count, -1)
    speed = np.linalg.norm(states[0].joint_qd.numpy().reshape(count, -1)[:, 2:5], axis=1)

    results = []
    for i, (diameter, depth, friction, camera) in enumerate(cases):
        rise = float(q[i, 4] - diameter / 2)
        results.append({'diameter': diameter, 'depth': depth, 'friction': friction, 'camera': camera,
                        'held': bool(rise > 0.08 and speed[i] < 0.02), 'rise': rise,
                        'jaw_deg': float(np.degrees(grip_angle[i]))})
    args.output.parent.mkdir(exist_ok=True)
    args.output.write_text(json.dumps(results, indent=1))
    for camera in sorted({case[3] for case in cases}):
        print(f'\nwrist camera mount: {camera}. H = held, . = lost, blank = does not fit')
        print('diameter  friction  ' + ' '.join(f'{-1000 * d:4.0f}' for d in DEPTHS) + '   depth of the centre [mm]')
        for diameter, friction in itertools.product(DIAMETERS, FRICTIONS):
            row = {r['depth']: r for r in results
                   if (r['diameter'], r['friction'], r['camera']) == (diameter, friction, camera)}
            cells = ['   ' + ('H' if row[d]['held'] else '.') if (d := float(depth)) in row else '    '
                     for depth in DEPTHS]
            print(f'{1000 * diameter:5.0f} mm    {friction:.1f}     ' + ' '.join(cells))


if __name__ == '__main__':
    main()
