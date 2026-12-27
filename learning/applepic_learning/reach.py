"""Which ground cells allow a top-down grasp from a given arm mount, and the joint torques to hold the apple."""

from dataclasses import dataclass

import numpy as np

from . import chassis, so101

GRIP_DEPTH = 0.100                 # m, fingers beyond the palm to the apple centre (m16_grip.py)
MAX_TILT = np.radians(15)          # gripper axis from vertical
LIMIT_MARGIN = np.radians(3)       # kept from every joint stop
HOLD_HEIGHT = 0.10                 # m, apple above the ground while held
CELL = 0.02
ROLLS = np.radians([-135, -90, -45, 0, 45, 90, 135])


@dataclass(frozen=True)
class Mount:
    """Arm base on the robot: x and y of the asset origin, height of the mounting face. The arm points forward."""

    name: str
    x: float
    y: float
    z: float

    @property
    def origin(self):
        return np.array([self.x, self.y, self.z - so101.BASE_BOTTOM_Z])


FORWARD = so101.rot_z(np.pi / 2)   # arm -y becomes robot +x


def grip_point(diameter):
    """Centre of a gripped apple in the gripper frame."""
    return np.array([so101.FIXED_JAW_X + diameter / 2, 0.0, -GRIP_DEPTH])


def surface_points(arm, per_hull=40, seed=0):
    """Vertices and random surface points of the collision hulls, per link."""
    import trimesh
    points = {}
    for index, (link, hulls) in enumerate(arm.hulls.items()):
        parts = []
        for _, vertices, faces in hulls:
            hull = trimesh.Trimesh(vertices, faces).convex_hull
            parts += [hull.vertices, trimesh.sample.sample_surface(hull, per_hull, seed=seed + index)[0]]
        points[link] = np.concatenate(parts)
    return points


class ReachStudy:
    """Joint configurations with the gripper pointing down, sampled once and reused for every mount."""

    def __init__(self, arm, step_deg=2.0):
        self.arm = arm
        self.points = surface_points(arm)
        step = np.radians(step_deg)
        low, high = arm.lower + LIMIT_MARGIN, arm.upper - LIMIT_MARGIN
        grids = [np.arange(low[j], high[j], step) for j in (1, 2, 3)]
        lift, elbow, wrist = (g.ravel() for g in np.meshgrid(*grids, indexing='ij'))
        q = np.zeros((lift.size, 6))
        q[:, 1], q[:, 2], q[:, 3] = lift, elbow, wrist
        down = []
        for chunk in np.array_split(q, 40):
            down.append(arm.forward(chunk)[1][:, 5, 2, 2])   # gripper z axis, world z component
        self.q = q[np.concatenate(down) > np.cos(MAX_TILT)]  # fingers along -z: pointing down when +1
        self.position, self.rotation = arm.forward(self.q)

    def candidates(self, height, diameter, roll):
        """Configurations whose gripped apple centre is at `height` in the arm frame (within 8 mm)."""
        c, s = np.cos(roll), np.sin(roll)
        # The roll joint turns the grip point about the gripper z axis.
        grip = grip_point(diameter)
        turned = np.array([c * grip[0], s * grip[0], grip[2]])
        centre = self.position[:, 5] + self.rotation[:, 5] @ turned
        near = np.abs(centre[:, 2] - height) < 0.008
        q = self.q[near].copy()
        q[:, 4] = roll
        return q, centre[near]

    def table(self, mount, diameter, lift):
        """All candidates for one apple size: joints, radius and bearing about the pan axis, worst torque ratio."""
        height = diameter / 2 + lift - mount.origin[2]
        joints, centres = [], []
        for roll in ROLLS:
            q, centre = self.candidates(height, diameter, roll)
            joints.append(q)
            centres.append(centre)
        q, centre = np.concatenate(joints), np.concatenate(centres)
        torque = np.abs(self.arm.gravity_torque(q, 0.25, grip_point(diameter)))
        relative = centre[:, :2] - self.arm.joint_position[0, :2]
        radius = np.hypot(*relative.T)
        return q, radius, np.arctan2(relative[:, 1], relative[:, 0]), torque

    def collides(self, mount, q, diameter, extra_boxes=()):
        """Arm against ground, chassis and itself, for each configuration (full joint vectors)."""
        position, rotation = self.arm.forward(q)
        apple = position[:, 5] + rotation[:, 5] @ grip_point(diameter)
        hit = np.zeros(len(q), bool)
        for index, link in enumerate(so101.LINKS):
            if link == 'base':
                continue
            local = position[:, None, index] + self.points[link] @ rotation[:, index].swapaxes(-1, -2)
            world = local @ FORWARD.T + mount.origin
            hit |= (world[..., 2] < 0.003).any(1)
            # The shoulder turns above its own base: it cannot reach the chassis it is bolted to.
            if link != 'shoulder':
                hit |= chassis.inside_boxes(world, 0.005).any(1)
                for low, high in extra_boxes:
                    hit |= ((world > low) & (world < high)).all(-1).any(1)
            if index >= 4:   # wrist and gripper against the arm base
                base = self.points['base']
                hit |= ((local > base.min(0) - 0.005) & (local < base.max(0) + 0.005)).all(-1).any(1)
            if index <= 3:   # apple against the links nearest to the shoulder
                hit |= (np.linalg.norm(local - apple[:, None], axis=-1) < diameter / 2).any(1)
        world_apple = apple @ FORWARD.T + mount.origin
        nearest = [np.linalg.norm(world_apple - np.clip(world_apple, low, high), axis=1)
                   for low, high in (*chassis.BOXES.values(), *extra_boxes)]
        return hit | (np.min(nearest, axis=0) < diameter / 2 + 0.005)

    def map(self, mount, diameter, xs, ys, tries=24, seed=0):
        """Reachable cells (len(xs), len(ys)) and the torques (..., 5) of the least loaded holding pose."""
        rng = np.random.default_rng(seed)
        pan = mount.origin[:2] + FORWARD[:2, :2] @ self.arm.joint_position[0, :2]
        jaw = np.radians(80 if diameter > 0.075 else 65)    # opened around the apple during the approach
        ok = np.zeros((len(xs), len(ys)), bool)
        torques = np.full((len(xs), len(ys), 5), np.nan)
        grasp, hold = self.table(mount, diameter, 0.0), self.table(mount, diameter, HOLD_HEIGHT)

        def find(table, radius, bearing, jaw_angle, best_first):
            q, radii, bearings, torque = table
            index = np.flatnonzero(np.abs(radii - radius) < CELL / 4)
            turn = (bearing - bearings[index] + np.pi) % (2 * np.pi) - np.pi
            pan_joint = self.pan_sign * turn
            allowed = (pan_joint > self.arm.lower[0] + LIMIT_MARGIN) & (pan_joint < self.arm.upper[0] - LIMIT_MARGIN)
            index, pan_joint = index[allowed], pan_joint[allowed]
            if not index.size:
                return None
            if best_first:
                order = np.argsort((torque[index] / self.arm.effort_limit[:5]).max(1))[:200]
                order = order[np.linspace(0, len(order) - 1, min(tries, len(order))).astype(int)]
            else:
                order = rng.permutation(index.size)[:tries]
            index, pan_joint = index[order], pan_joint[order]
            full = q[index].copy()
            full[:, 0], full[:, 5] = pan_joint, jaw_angle
            free = np.flatnonzero(~self.collides(mount, full, diameter))
            return None if not free.size else torque[index[free[0]]]

        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                offset = FORWARD[:2, :2].T @ (np.array([x, y]) - pan)
                radius, bearing = np.hypot(*offset), np.arctan2(offset[1], offset[0])
                if find(grasp, radius, bearing, jaw, False) is None:
                    continue
                torque = find(hold, radius, bearing, np.radians(50), True)
                if torque is not None:
                    ok[i, j], torques[i, j] = True, torque
        return ok, torques

    @property
    def pan_sign(self):
        """+1 if a positive shoulder_pan turns the arm counter-clockwise seen from above."""
        q = np.zeros((2, 6))
        q[1, 0] = 0.1
        tip = self.arm.forward(q)[0][:, 5, :2] - self.arm.joint_position[0, :2]
        return float(np.sign(tip[0, 0] * tip[1, 1] - tip[0, 1] * tip[1, 0]))


def largest_square(ok):
    """(side, i, j) of the largest all-true square of cells, (i, j) its first corner."""
    best, size = (0, 0, 0), np.zeros(ok.shape, int)
    for i in range(ok.shape[0]):
        for j in range(ok.shape[1]):
            if ok[i, j]:
                size[i, j] = 1 + (min(size[i - 1, j], size[i, j - 1], size[i - 1, j - 1]) if i and j else 0)
                if size[i, j] > best[0]:
                    best = (int(size[i, j]), i - size[i, j] + 1, j - size[i, j] + 1)
    return best
