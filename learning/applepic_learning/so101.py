"""SO-101 arm read from the Isaac Lab asset: Newton model, batched kinematics and gravity torques.

Frames are those of the asset. The arm base frame has z up and its mounting face at `BASE_BOTTOM_Z`; at joint
zero the arm points to -y. The `gripper` body has its fingers along -z, the fixed jaw on the -x side.
"""

from dataclasses import dataclass, field

import numpy as np

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
LINKS = ('base', 'shoulder', 'upper_arm', 'lower_arm', 'wrist', 'gripper', 'moving_jaw_so101_v1')
BASE_BOTTOM_Z = 0.030       # m, underside of the base in the arm base frame
FINGERTIP_Z = -0.104        # m, end of the fixed jaw in the gripper frame
FIXED_JAW_X = -0.0088       # m, inner face of the fixed jaw tip in the gripper frame
PALM_Z = -0.0422            # m, lowest point of the housing between the jaws, camera mount excluded
CAMERA_MOUNT_LABELS = ('Cube', 'Cylinder')  # gripper colliders of the wrist camera and its mount
GRAVITY = 9.81


def make_builder():
    """Newton builder holding the arm, fixed to the world, with the system-identified joint dynamics."""
    import newton
    import newton.usd
    from pxr import Usd

    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR, retrieve_file_path

    path = retrieve_file_path(
        f'{ISAAC_NUCLEUS_DIR}/Robots_Multiphysics/RobotStudio/so101_new_calib_SysID/so101_new_calib.usda')
    stage = Usd.Stage.Open(path)
    variants = stage.GetDefaultPrim().GetVariantSets()
    for name, choice in (('Robot', 'robot'), ('Sensor', 'sensors'), ('Physics', 'physics')):
        variants.GetVariantSet(name).SetVariantSelection(choice)
    builder = newton.ModelBuilder()
    newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
    resolvers = (newton.usd.SchemaResolverNewton, newton.usd.SchemaResolverMjc, newton.usd.SchemaResolverPhysx)
    builder.add_usd(stage, schema_resolvers=[resolver() for resolver in resolvers], enable_self_collisions=False)
    links = [label.rsplit('/', 1)[-1] for label in builder.body_label]
    assert tuple(links) == LINKS, links
    return builder


def quat_matrix(quaternion):
    """Rotation matrices of (x, y, z, w) quaternions."""
    x, y, z, w = np.moveaxis(np.asarray(quaternion, float), -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def rot_z(angle):
    angle = np.asarray(angle, float)
    c, s, o, i = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    return np.stack([np.stack([c, -s, o], -1), np.stack([s, c, o], -1), np.stack([o, o, i], -1)], -2)


@dataclass
class Arm:
    """Kinematic and mass parameters, all joints revolute about the local z axis of their frame."""

    joint_position: np.ndarray   # (6, 3) in the parent link
    joint_rotation: np.ndarray   # (6, 3, 3)
    lower: np.ndarray            # rad
    upper: np.ndarray
    effort_limit: np.ndarray     # N m
    stiffness: np.ndarray        # N m / rad
    friction: np.ndarray         # N m
    mass: np.ndarray             # (7,) kg, base first
    com: np.ndarray              # (7, 3) in the link
    hulls: dict = field(default_factory=dict)  # link -> [(label, vertices, faces)], collision meshes

    @classmethod
    def from_builder(cls, builder):
        starts = [builder.joint_qd_start[i] for i, label in enumerate(builder.joint_label)
                  if label.rsplit('/', 1)[-1] in JOINTS]
        joints = [i for i, label in enumerate(builder.joint_label) if label.rsplit('/', 1)[-1] in JOINTS]
        frames = np.array([list(builder.joint_X_p[i]) for i in joints])
        assert np.allclose([list(builder.joint_X_c[i]) for i in joints], [0, 0, 0, 0, 0, 0, 1])
        assert np.allclose([list(builder.joint_axis[i]) for i in starts], [0, 0, 1])

        def dof(values):
            return np.array([values[i] for i in starts], float)

        hulls = {link: [] for link in LINKS}
        import newton
        for i, label in enumerate(builder.shape_label):
            if not builder.shape_flags[i] & newton.ShapeFlags.COLLIDE_SHAPES:
                continue
            transform = np.array(list(builder.shape_transform[i]))
            source = builder.shape_source[i]
            vertices = np.asarray(source.vertices) * np.array(list(builder.shape_scale[i]))
            vertices = vertices @ quat_matrix(transform[3:]).T + transform[:3]
            hulls[LINKS[builder.shape_body[i]]].append(
                (label.rsplit('/', 1)[-1], vertices, np.asarray(source.indices).reshape(-1, 3)))
        return cls(frames[:, :3], quat_matrix(frames[:, 3:]), dof(builder.joint_limit_lower),
                   dof(builder.joint_limit_upper), dof(builder.joint_effort_limit), dof(builder.joint_target_ke),
                   dof(builder.joint_friction), np.array(builder.body_mass, float),
                   np.array([list(c) for c in builder.body_com], float), hulls)

    def forward(self, q):
        """Positions (..., 7, 3) and rotations (..., 7, 3, 3) of the links in the arm base frame."""
        q = np.asarray(q, float)
        shape = q.shape[:-1]
        positions = [np.zeros((*shape, 3))]
        rotations = [np.broadcast_to(np.eye(3), (*shape, 3, 3))]
        for j in range(6):
            positions.append(positions[-1] + rotations[-1] @ self.joint_position[j])
            rotations.append(rotations[-1] @ self.joint_rotation[j] @ rot_z(q[..., j]))
        return np.stack(positions, -2), np.stack(rotations, -3)

    def gravity_torque(self, q, load=0.0, load_point=(0.0, 0.0, 0.0)):
        """Torque (..., 5) [N m] the arm motors must supply to hold still, `load` [kg] being fixed in the gripper."""
        positions, rotations = self.forward(q)
        centres = positions + np.einsum('...ijk,ik->...ij', rotations, self.com)
        loaded = positions[..., 5, :] + rotations[..., 5, :, :] @ np.asarray(load_point, float)
        torques = []
        for j in range(5):
            axis, origin = rotations[..., j + 1, :, 2], positions[..., j + 1, :]
            # Weight (0, 0, -m g) at p gives the moment about the joint z . ((p - o) x F).
            arm = (centres[..., j + 1:, :] - origin[..., None, :]) * self.mass[j + 1:, None]
            moment = arm.sum(-2) + load * (loaded - origin)
            torques.append(GRAVITY * (axis[..., 0] * moment[..., 1] - axis[..., 1] * moment[..., 0]))
        return np.stack(torques, -1)


def load_arm():
    return Arm.from_builder(make_builder())
