"""Physics of the realistic world with Newton (MuJoCo solver): robot, apples, trunk, uneven ground. No glue, no plugin."""
import numpy as np
import warp as wp

import newton
from newton import JointTargetMode, ShapeFrictionMode

from .scene import Ground
from .urdf import Robot, rpy_matrix

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
WHEELS = ('left_wheel_joint', 'right_wheel_joint')
# Servos: values identified on a real SO-101 by NVIDIA, read from the Isaac Lab asset of the training.
STIFFNESS = (48.42, 47.78, 14.72, 43.61, 54.87, 68.25)      # N m/rad
DRIVE_DAMPING = (3.335, 2.563, 0.343, 4.139, 2.968, 2.819)  # N m s/rad
DAMPING = (1.591, 0.561, 0.797, 1.072, 1.638, 0.959)
FRICTION = (0.347, 0.345, 0.411, 0.248, 0.222, 0.083)       # N m
ARMATURE = (0.0676, 0.0276, 0.0377, 0.0507, 0.0549, 0.0776) # kg m2
EFFORT = 2.94                                               # N m, 12 V servo (D28)
# Gear motors with encoders, assumed: they hold a position that turns at the wanted speed. With a damper alone the stopped robot
# crept down the bumps by several mm/s.
WHEEL_STIFFNESS, WHEEL_GAIN, WHEEL_EFFORT, WHEEL_ARMATURE = 60.0, 5.0, 6.0, 0.01
# A contact takes the larger friction of its two shapes. Rubber pads and apples on the ground: middle of the ranges of the training.
PAD_FRICTION, WHEEL_FRICTION, GROUND_FRICTION, APPLE_FRICTION, BOARD_FRICTION = 1.0, 0.8, 0.55, 0.4, 0.3    # the others are assumed
SOLIMP = (0.7, 0.95, 0.0001, 0.5, 2.0)                      # contact model of the training
CONTACT_STIFFNESS, CONTACT_DAMPING = 1.57e5, 1.12e3
RATE = 480                                                  # Hz, as in the training
NOSLIP = 3      # passes of MuJoCo against slow slip: without them an apple at rest rolls down a gentle slope at 1 to 3 mm/s
HALF_FOAM, FOAM_BIT = 0.005, 1 << 20
FINGERS = ('gripper_link', 'moving_jaw_so101_v1_link')
BUMPER = ('bumper', 'cabin', 'arm_guard')                   # first collisions of base_link in the xacro, as for the sensor of Gazebo


def transform(matrix):
    return wp.transform(wp.vec3(*map(float, matrix[:3, 3])), wp.quat_from_matrix(wp.mat33(matrix[:3, :3].astype(np.float32))))


def matrices(poses):
    """(n, 4, 4) matrices of (n, 7) poses x y z qx qy qz qw."""
    x, y, z, w = np.moveaxis(poses[:, 3:], -1, 0)
    out = np.tile(np.eye(4), (len(poses), 1, 1))
    out[:, :3, :3] = np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)
    out[:, :3, 3] = poses[:, :3]
    return out


class World:
    """One robot at `start` (x, y, yaw), the apples and the trunks of `config`. `cpu`: MuJoCo in C instead of MuJoCo Warp.

    `field`: centre and half sides of the ground, a square of 6 m around the first tree by default.
    """

    def __init__(self, robot: Robot, config, apples, ground: Ground, start, field=None, cpu=True, substeps_rate=RATE, pad_friction=PAD_FRICTION):
        self.ground = ground
        builder = newton.ModelBuilder()
        newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
        builder.rigid_gap = 0.001       # m, distance from which contacts are computed: the default finds thousands of them on the ground
        shape = builder.default_shape_cfg
        shape.ke, shape.kd, shape.mu, shape.mu_torsional, shape.mu_rolling = CONTACT_STIFFNESS, CONTACT_DAMPING, BOARD_FRICTION, 0.0, 0.0
        x, y, yaw = start
        lift = float(max(ground.height(x + dx, y + dy) for dx in (-0.39, 0, 0.2) for dy in (-0.28, 0, 0.28)))
        base = np.eye(4)
        base[:3, :3], base[:3, 3] = rpy_matrix((0, 0, yaw)), (x, y, lift + 0.005)
        builder.add_urdf(robot.path, xform=transform(base), floating=True, collapse_fixed_joints=True, enable_self_collisions=True)
        self.links = {label.rsplit('/', 1)[-1]: i for i, label in enumerate(builder.body_label)}
        self.dof, self.coordinate = {'base': 0}, {'base': 0}        # the robot itself, for `place`
        for i, label in enumerate(builder.joint_label):
            name = label.rsplit('/', 1)[-1]
            self.dof[name], self.coordinate[name] = builder.joint_qd_start[i], builder.joint_q_start[i]
        for k, name in enumerate(JOINTS):
            d, q = self.dof[name], self.coordinate[name]
            builder.joint_target_mode[d] = int(JointTargetMode.POSITION)
            builder.joint_target_ke[d], builder.joint_target_kd[d] = STIFFNESS[k], DRIVE_DAMPING[k]
            builder.joint_damping[d], builder.joint_friction[d], builder.joint_armature[d] = DAMPING[k], FRICTION[k], ARMATURE[k]
            builder.joint_effort_limit[d] = EFFORT
            builder.joint_q[q] = builder.joint_target_q[q] = robot.stowed[name]
        for name in WHEELS:
            d = self.dof[name]
            builder.joint_target_mode[d] = int(JointTargetMode.POSITION_VELOCITY)
            builder.joint_target_ke[d], builder.joint_target_kd[d] = WHEEL_STIFFNESS, WHEEL_GAIN
            builder.joint_effort_limit[d], builder.joint_armature[d] = WHEEL_EFFORT, WHEEL_ARMATURE
        for i, body in enumerate(builder.shape_body):
            name = builder.body_label[body].rsplit('/', 1)[-1]
            if name in FINGERS or name.endswith('wheel_link'):
                builder.shape_material_mu[i] = pad_friction if name in FINGERS else WHEEL_FRICTION
        # The caster is a ball without friction, as in Gazebo: it needs priority over the ground.
        slippery = [i for i, kind in enumerate(builder.shape_type) if kind == newton.GeoType.SPHERE and builder.shape_body[i] == 0]
        assert slippery
        for i in slippery:
            builder.shape_material_mu[i], builder.shape_material_friction_mode[i] = 0.0, int(ShapeFrictionMode.NONE)

        rolling = config['apples']['rolling_resistance']
        fruit = newton.ModelBuilder.ShapeConfig(density=0.0, ke=CONTACT_STIFFNESS, kd=CONTACT_DAMPING, mu=APPLE_FRICTION, mu_torsional=0.0, mu_rolling=0.0)
        for apple in apples:
            place = np.eye(4)
            place[:3, :3] = rpy_matrix(apple.shape.rpy)
            place[:3, 3] = apple.x, apple.y, float(ground.height(apple.x, apple.y)) + apple.shape.rest_height() + 0.003
            self.coordinate[apple.name], self.dof[apple.name] = builder.joint_coord_count, builder.joint_dof_count
            self.links[apple.name] = body = builder.add_body(
                xform=transform(place), mass=apple.shape.mass, inertia=wp.mat33(np.diag(apple.shape.inertia).astype(np.float32)),
                label=apple.name, lock_inertia=True)
            for sx, sy, sz, r in apple.shape.spheres:
                builder.add_shape_sphere(body, xform=wp.transform((sx, sy, sz), wp.quat_identity()), radius=r, cfg=fruit)
        soil = newton.ModelBuilder.ShapeConfig(ke=CONTACT_STIFFNESS, kd=CONTACT_DAMPING, mu=GROUND_FRICTION, mu_torsional=rolling['torsional'],
                                               mu_rolling=rolling['rolling'], friction_mode=ShapeFrictionMode.SLIDING_TORSIONAL_ROLLING)
        center, half = field or (config['trees'][0], (3.0, 3.0))
        _, _, z = ground.grid(center, half, 0.05)
        first = builder.shape_count
        builder.add_shape_heightfield(heightfield=newton.Heightfield(z.astype(np.float32), *z.shape, hx=half[0], hy=half[1]),
                                      xform=wp.transform((*center, 0.0), wp.quat_identity()), cfg=soil, label='ground')
        for k, (tx, ty) in enumerate(config['trees']):
            high = config['tree']['trunk_height']
            builder.add_shape_cylinder(-1, xform=wp.transform((tx, ty, high / 2), wp.quat_identity()), radius=config['tree']['trunk_radius'],
                                       half_height=high / 2, label=f'trunk_{k}')
        attributes = builder.custom_attributes
        attributes['mujoco:geom_solimp'].values = dict.fromkeys(range(builder.shape_count), SOLIMP)
        attributes['mujoco:geom_priority'].values = dict.fromkeys(slippery, 1)

        self.model = builder.finalize(device='cpu' if cpu else 'cuda:0')
        self.dt = 1.0 / substeps_rate
        self.solver = newton.solvers.SolverMuJoCo(
            self.model, solver='newton', integrator='implicitfast', cone='elliptic', impratio=10.0, iterations=50, ls_iterations=50,
            use_mujoco_cpu=cpu, njmax=1200, nconmax=300)
        if cpu:
            self.solver.mj_model.opt.noslip_iterations = NOSLIP
        # Name of each MuJoCo shape: its moving body, the part of the bumper sensor, 'ground' or 'trunk_<n>'
        bodies = {i: name for name, i in self.links.items()}
        solid = [i for i in range(builder.shape_count) if builder.shape_body[i] == 0 and builder.shape_flags[i] & newton.ShapeFlags.COLLIDE_SHAPES]
        parts = dict(zip(solid, BUMPER))
        names = [parts.get(i) or bodies.get(builder.shape_body[i]) or builder.shape_label[i] for i in range(builder.shape_count)]
        self.shape_names = [names[i] for i in self.solver.mjc_geom_to_newton_shape.numpy()[0]]
        self.state, self.other, self.control = self.model.state(), self.model.state(), self.model.control()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        self.time = 0.0
        self.targets = self.control.joint_target_q.numpy().copy()
        self.speeds = self.control.joint_target_qd.numpy().copy()

    def free_foam(self):
        """The foam of the crate touches the apples and nothing else: a finger pushes it in (D35)."""
        model, names = self.solver.mj_model, self.shape_names
        base = next(model.geom_bodyid[i] for i, n in enumerate(names) if n == 'base_footprint')
        foam = [i for i in range(model.ngeom) if model.geom_bodyid[i] == base and model.geom_type[i] == 6 and
                np.abs(model.geom_size[i][:2] - HALF_FOAM).min() < 1e-6]
        assert len(foam) == 7, foam
        model.geom_contype[foam], model.geom_conaffinity[foam] = FOAM_BIT, 0
        model.geom_conaffinity[[i for i, n in enumerate(names) if n.startswith('apple_')]] |= FOAM_BIT

    def drive(self, linear, angular, separation=0.56, radius=0.125):
        for name, side in zip(WHEELS, (-1, 1)):
            self.speeds[self.dof[name]] = (linear + side * angular * separation / 2) / radius
        self.control.joint_target_qd.assign(self.speeds)

    def _turn_wheels(self):
        """Move the place asked from each wheel, never further ahead than the torque of its motor can pull."""
        q, lead = self.state.joint_q.numpy(), WHEEL_EFFORT / WHEEL_STIFFNESS
        for name in WHEELS:
            c = self.coordinate[name]
            self.targets[c] = np.clip(self.targets[c] + self.speeds[self.dof[name]] * self.dt, q[c] - lead, q[c] + lead)
        self.control.joint_target_q.assign(self.targets)

    def move_arm(self, joints):
        for name, value in zip(JOINTS, joints):
            self.targets[self.coordinate[name]] = value

    def place(self, name, xyz, quaternion=(0.0, 0.0, 0.0, 1.0)):
        """Put an apple, or the robot (`base`), somewhere, at rest."""
        c, d = self.coordinate[name], self.dof[name]
        q, qd = self.state.joint_q.numpy(), self.state.joint_qd.numpy()
        q[c:c + 7], qd[d:d + 6] = (*xyz, *quaternion), 0.0
        self.state.joint_q.assign(q), self.state.joint_qd.assign(qd)
        newton.eval_fk(self.model, self.state.joint_q, self.state.joint_qd, self.state)

    def step(self, count=1):
        for _ in range(count):
            self._turn_wheels()
            self.solver.step(self.state, self.other, self.control, None, self.dt)
            self.state, self.other = self.other, self.state
            self.time += self.dt

    def poses(self):
        """Pose matrix of each moving body, by name."""
        all_poses = matrices(self.state.body_q.numpy())
        return {name: all_poses[i] for name, i in self.links.items()}

    def joints(self, names=JOINTS):
        q = self.state.joint_q.numpy()
        return np.array([q[self.coordinate[name]] for name in names])

    def joint_speeds(self, names=JOINTS):
        qd = self.state.joint_qd.numpy()
        return np.array([qd[self.dof[name]] for name in names])

    def contacts(self):
        """[(name, name, normal force [N], place)] of the shapes that touch now (MuJoCo on the CPU only)."""
        data = self.solver.mj_data
        contact = data.contact
        rows = np.asarray(contact.efc_address)
        out = []
        for k in np.flatnonzero(rows >= 0):
            force = float(data.efc_force[rows[k]])
            if force > 0:
                a, b = contact.geom[k]
                out.append((self.shape_names[a], self.shape_names[b], force, contact.pos[k].copy()))
        return out

    def held(self, contacts, least=0.05):
        """Name of the apple that both fingers touch, or None: same rule and threshold as in the training."""
        touched = [set(), set()]
        for a, b, force, _ in contacts:
            for finger, apples in zip(FINGERS, touched):
                if finger in (a, b) and force > least:
                    apples.add(b if a == finger else a)
        return next((name for name in sorted(touched[0] & touched[1]) if name.startswith('apple_')), None)
