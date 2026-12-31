"""Robot layouts compared before the prototype (D34): what the arm reaches on the ground and in the crate, balance.

Robot frame: x forward from the wheel axis, y left, z up from the ground, metres. Candidates only: the robot simulated
of the branch `main` is the one of `chassis.py` and `mount.py`.
"""

from dataclasses import dataclass

import numpy as np

from . import reach, so101

LARGEST = 0.09            # m, apple the crate is made for
PITCH = 0.105             # m between two apples of the crate: room for the fingers
FLOOR, WALL = 0.010, 0.006
SERVO_TORQUE = 2.94       # N m, stall torque of the 12 V servos
WRIST_CAMERA = np.array([-0.0019, 0.0523, -0.0585])   # in the gripper frame, from the asset
ROLLS = np.radians([-135, -90, -60, -30, 0, 30, 60, 90, 135])


@dataclass(frozen=True)
class Layout:
    """`crates`: (x0, x1, y0, y1). `yaw`: middle of the pan range, 0 = forward. `caster`: x, y, wheel radius."""

    name: str
    arm: tuple            # x, y of the pan axis, height of the mounting face
    yaw: float            # deg
    crates: tuple
    crate_z: float        # underside
    wall: float           # crate wall above its floor
    cabin: tuple          # x0, x1
    cabin_z: float        # underside
    wheel: tuple          # radius, y of its middle
    caster: tuple
    camera: tuple         # head camera
    battery: float        # kg
    frame: tuple = ()     # other boxes: rails, motors, arm plate, bumper
    hole: float = 0.0     # diameter of the hole each apple sits on, 0 = flat floor
    unused: tuple = ()    # seats out of reach, left without a hole
    tray: tuple = ()      # tilted crate instead of `crates`: see `tray_boxes`
    apples: tuple = ()    # ten apples at rest in the tray, from scripts/check_crate.py

    @property
    def crate_front(self):
        """Foremost point of the crates."""
        return self.tray[1] if self.tray else max(c[1] for c in self.crates)

    @property
    def rim(self):
        """Highest wall."""
        if self.tray:
            return max(high[2] for _, high in tray_boxes(*self.tray))
        return self.crate_z + FLOOR + self.wall

    def boxes(self, tray=True):
        """Everything fixed on the robot that the arm could hit, the tilted crate cut in slices if `tray`."""
        radius, y = self.wheel
        boxes = [((self.cabin[0], -0.25, self.cabin_z), (self.cabin[1], 0.25, 0.36))]
        boxes += [((-radius, s * y - 0.025, 0.0), (radius, s * y + 0.025, 2 * radius)) for s in (1, -1)]
        if self.tray:
            boxes += tray_boxes(*self.tray) if tray else []
        else:
            for crate in self.crates:
                boxes += crate_boxes(*crate, self.crate_z, self.wall)
        return [*boxes, *self.frame]

    def seats(self, diameter=LARGEST):
        """Centres of the apples in the crates."""
        if self.tray:
            return np.array(self.apples)
        height = np.sqrt((diameter / 2) ** 2 - (self.hole / 2) ** 2)
        seats = np.concatenate([crate_seats(*c, self.crate_z + FLOOR + height) for c in self.crates])
        return np.delete(seats, list(self.unused), axis=0)


def tray_panels(length, step, step_y, wall, front_wall, guides=(), width=0.50):
    """Boards of the crate of D35 in its own frame: origin at the front edge of its underside, x forward along the floor."""
    half, w, high, low = width / 2, WALL, FLOOR + wall, FLOOR + front_wall
    return [((-length, -half, 0), (-step, half, FLOOR)), ((-step, -half, 0), (0, step_y, FLOOR)),
            ((-length, -half, 0), (-length + w, half, high)), ((-length, -half, 0), (0, -half + w, high)),
            ((-length, half - w, 0), (-step, half, high)), ((-w, -half, 0), (0, step_y, low)),
            ((-step, step_y - w, 0), (0, step_y, low)), ((-step - w, step_y - w, 0), (-step, half, low))]


def tray_guides(*panels):
    """Upright boards across the corners, where apples would be out of reach: (middle, rotation, half size) in the crate frame."""
    guides, boards = panels[5] if len(panels) > 5 else (), []
    for x0, y0, x1, y1, height in guides:
        size, angle = np.hypot(x1 - x0, y1 - y0), np.arctan2(y1 - y0, x1 - x0)
        c, s = np.cos(angle), np.sin(angle)
        boards.append((np.array([(x0 + x1) / 2, (y0 + y1) / 2, (FLOOR + height) / 2]),
                       np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([size, WALL, FLOOR + height]) / 2))
    return boards


def tray_boxes(tilt, front, z, *panels, slices=0.03):
    """The same boards in the robot frame, nose down by `tilt` degrees, cut in slices that follow the slope.

    `front`, `z`: front edge of the underside. `panels`: arguments of `tray_panels`.
    """
    c, s, boxes = np.cos(np.radians(tilt)), np.sin(np.radians(tilt)), []
    for low, high in tray_panels(*panels):
        edges = np.linspace(low[0], high[0], max(1, round((high[0] - low[0]) / slices)) + 1)
        for a, b in zip(edges, edges[1:]):
            x = [front + c * u + s * v for u in (a, b) for v in (low[2], high[2])]
            middle = -s * (a + b) / 2
            boxes.append(((min(x), low[1], z + middle + c * low[2]), (max(x), high[1], z + middle + c * high[2])))
    return boxes


def crate_boxes(x0, x1, y0, y1, z, wall):
    """Floor and four walls of an open box."""
    top, w = z + FLOOR + wall, WALL
    return [((x0, y0, z), (x1, y1, z + FLOOR)), ((x0, y0, z), (x0 + w, y1, top)), ((x1 - w, y0, z), (x1, y1, top)),
            ((x0, y0, z), (x1, y0 + w, top)), ((x0, y1 - w, z), (x1, y1, top))]


def crate_seats(x0, x1, y0, y1, z):
    """Largest number of apples in staggered rows, `PITCH` apart. Rows along x or along y."""
    margin, best = WALL + LARGEST / 2 + 0.003, []
    for swap in (False, True):
        a0, a1, b0, b1 = (y0, y1, x0, x1) if swap else (x0, x1, y0, y1)
        length, depth, row = a1 - a0 - 2 * margin, b1 - b0 - 2 * margin, PITCH * np.sqrt(3) / 2
        if min(length, depth) < 0:
            continue
        rows, count = int(depth / row + 1e-6) + 1, int(length / PITCH + 1e-6) + 1
        left = length - (count - 1) * PITCH
        full = left >= PITCH / 2                     # the shifted rows are as long as the others
        for first in (0, 1):
            seats = []
            for i in range(rows):
                odd = (i + first) % 2
                number = count - 1 if odd and not full else count
                start = (left - (PITCH / 2 if full else 0)) / 2 + (PITCH / 2 if odd else 0)
                b = b0 + margin + (depth - (rows - 1) * row) / 2 + i * row
                seats += [(b, a0 + margin + start + j * PITCH) if swap else (a0 + margin + start + j * PITCH, b)
                          for j in range(number)]
            if len(seats) > len(best):
                best = seats
    return np.array([(x, y, z) for x, y in best])


class Poses:
    """Arm poses with the gripper pointing down, for one apple size, sorted by distance from the pan axis."""

    def __init__(self, study, diameter):
        joints, centres = [], []
        for roll in ROLLS:
            turned = so101.rot_z(roll) @ reach.grip_point(diameter)
            q = study.q.copy()
            q[:, 4] = roll
            joints.append(q)
            centres.append(study.position[:, 5] + study.rotation[:, 5] @ turned)
        q, centre = np.concatenate(joints), np.concatenate(centres)
        offset = centre[:, :2] - study.arm.joint_position[0, :2]
        radius = np.hypot(*offset.T)
        order = np.argsort(radius)
        self.diameter, self.q, self.radius = diameter, q[order], radius[order]
        self.height = centre[order, 2] - so101.BASE_BOTTOM_Z
        self.bearing = np.arctan2(offset[order, 1], offset[order, 0])


def wrist_camera_points():
    """Surface of the camera module (2 x 3.2 x 3.2 cm) in the gripper frame: same place as `wrist_camera_link` of the URDF."""
    grid = np.stack(np.meshgrid(*[np.linspace(-1, 1, 5)] * 3, indexing='ij'), -1).reshape(-1, 3)
    box = grid[np.abs(grid).max(1) > 0.99] * (0.010, 0.016, 0.016) - (0.011, 0, 0)
    s, c = np.sin(0.9634), np.cos(0.9634)
    turn = so101.rot_z(-np.pi / 2) @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ np.diag([1.0, -1.0, -1.0])
    return box @ turn.T + WRIST_CAMERA


class Cell:
    """The arm on one layout: collision-free poses for an apple anywhere around the robot."""

    sunk = 0.0      # m, how much nearer the palm than `reach.grip_point` the held apple sits

    def __init__(self, study, layout, extra=()):
        self.arm, self.pan_sign = study.arm, study.pan_sign
        self.points = {**study.points, 'gripper': np.concatenate([study.points['gripper'], wrist_camera_points()])}
        self.pan, self.z = np.array(layout.arm[:2]), layout.arm[2]
        self.turn = so101.rot_z(np.radians(layout.yaw)) @ reach.FORWARD
        self.boxes = [(np.array(low), np.array(high)) for low, high in (*layout.boxes(tray=False), *extra)]
        self.tray = None                             # (origin, rotation, boards) of the tilted crate
        if layout.tray:
            tilt, front, z, *panels = layout.tray
            c, s = np.cos(np.radians(tilt)), np.sin(np.radians(tilt))
            self.guides = tray_guides(*panels)
            self.tray = (np.array([front, 0, z]), np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
                         [(np.array(low), np.array(high)) for low, high in tray_panels(*panels)])
        self.rng = np.random.default_rng(0)

    def world(self, points):
        origin = np.array([*self.arm.joint_position[0, :2], so101.BASE_BOTTOM_Z])
        return (points - origin) @ self.turn.T + np.array([*self.pan, self.z])

    def links(self, q):
        """Surface points of the links in the robot frame, (poses, points, 3) per link, and the gripper pose."""
        position, rotation = self.arm.forward(q)
        points = {link: position[:, None, i] + self.points[link] @ rotation[:, i].swapaxes(-1, -2)
                  for i, link in enumerate(so101.LINKS)}
        return points, position[:, 5], rotation[:, 5]

    def collides(self, q, diameter, apples=(), holding=True, margin=0.0, held_margin=0.0):
        """Arm and held apple against the robot, the ground, the arm itself and the other `apples`.

        `apples`: x, y, z, and the diameter when it is not 9 cm.

        `margin`: more distance to keep between the arm and the robot or the apples; `held_margin`: the same around the held apple.
        """
        spheres = [(np.asarray(a[:3]), a[3] if len(a) > 3 else LARGEST) for a in apples]
        links, position, rotation = self.links(q)
        held = position + rotation @ (reach.grip_point(diameter) + (0, 0, self.sunk))
        hit = np.zeros(len(q), bool)
        base = self.points['base'].min(0) - 0.005, self.points['base'].max(0) + 0.005
        shoulder = links['shoulder'].min(1)[:, None] - 0.003, links['shoulder'].max(1)[:, None] + 0.003
        for index, link in enumerate(so101.LINKS[1:], start=1):
            local = links[link]
            if index >= 4:
                for low, high in (base, shoulder):
                    hit |= ((local > low) & (local < high)).all(-1).any(1)
            elif holding:
                hit |= (np.linalg.norm(local - held[:, None], axis=-1) < diameter / 2).any(1)
            if index == 1:
                continue                             # turns above its own base
            world = self.world(local)
            hit |= (world[..., 2] < 0.003).any(1)
            for points, boxes in self._frames(world):
                first, last = points.min((0, 1)), points.max((0, 1))
                for low, high in boxes:
                    if (last > low - 0.004 - margin).all() and (first < high + 0.004 + margin).all():      # most boxes are far away
                        hit |= ((points > low - 0.004 - margin) & (points < high + 0.004 + margin)).all(-1).any(1)
            first, last = world.min((0, 1)), world.max((0, 1))
            for apple, size in spheres:
                near = size / 2 - 0.002 + margin
                if (last > apple - near).all() and (first < apple + near).all():
                    hit |= (((world - apple)**2).sum(-1) < near * abs(near)).any(1)
        if holding:
            centre = self.world(held)
            for points, boxes in self._frames(centre):
                for low, high in boxes:
                    hit |= np.linalg.norm(points - np.clip(points, low, high), axis=1) < diameter / 2 - 0.001 + held_margin
            for apple, size in spheres:
                hit |= np.linalg.norm(centre - apple, axis=1) < (diameter + size) / 2 - 0.004 + held_margin
        return hit

    def _frames(self, points):
        """The same points in the frame of each group of boxes."""
        yield points, self.boxes
        if self.tray:
            origin, turn, boards = self.tray
            local = (points - origin) @ turn
            yield local, boards
            for middle, rotation, half in self.guides:
                yield (local - middle) @ rotation, [(-half, half)]

    def pose(self, poses, centre, jaw_deg, apples=(), tries=48, least_torque=False):
        """Joint angles that put the apple at `centre` without collision, or None (at most `tries` poses tested)."""
        offset = self.turn[:2, :2].T @ (np.asarray(centre[:2]) - self.pan)
        radius, bearing = np.hypot(*offset), np.arctan2(offset[1], offset[0])
        first, last = np.searchsorted(poses.radius, [radius - 0.006, radius + 0.006])
        index = first + np.flatnonzero(np.abs(poses.height[first:last] - (centre[2] - self.z)) < 0.008)
        pan = self.pan_sign * ((bearing - poses.bearing[index] + np.pi) % (2 * np.pi) - np.pi)
        inside = (pan > self.arm.lower[0] + reach.LIMIT_MARGIN) & (pan < self.arm.upper[0] - reach.LIMIT_MARGIN)
        index, pan = index[inside], pan[inside]
        if not index.size:
            return None
        if least_torque:
            torque = np.abs(self.arm.gravity_torque(poses.q[index], 0.25, reach.grip_point(poses.diameter)))
            order = np.argsort(torque.max(1))[:3 * tries:3]
        else:
            order = self.rng.permutation(index.size)[:tries]
        q = poses.q[index[order]].copy()
        q[:, 0], q[:, 5] = pan[order], np.radians(jaw_deg)
        free = np.flatnonzero(~self.collides(q, poses.diameter, apples))
        return q[free[0]] if free.size else None

    def picks(self, poses, centre, apples=(), tries=48):
        """The apple at `centre` can be taken there and held 10 cm higher."""
        jaw = 80 if poses.diameter > 0.075 else 65
        return (self.pose(poses, centre, jaw, apples, tries) is not None
                and self.pose(poses, (*centre[:2], centre[2] + 0.10), 55) is not None)

    def empties(self, poses, seats, rim, neighbours=None):
        """Indices of the seats of a full crate the arm can empty, in an order that works.

        `neighbours`: the largest apples in the same seats, when `seats` holds smaller ones.
        """
        neighbours = seats if neighbours is None else neighbours
        jaw = 80 if poses.diameter > 0.075 else 65
        above = [self.pose(poses, (*seat[:2], rim + poses.diameter / 2 + 0.012), 55) is not None for seat in seats]
        left, done = list(range(len(seats))), []
        while True:
            taken = []
            for i in list(left):
                others = [neighbours[j] for j in left if j != i]
                if above[i] and self.pose(poses, seats[i], jaw, others, tries=90) is not None:
                    left.remove(i)
                    taken.append(i)
            if not taken:
                return done
            done += taken

    def path(self, poses, start, end, attempts=60):
        """A collision-free joint path between two places of a held apple, straight or through one more pose."""
        def free(a, b):
            blend = np.linspace(0, 1, 26)[:, None]
            return not self.collides(a + blend * (b - a), poses.diameter).any()
        for _ in range(attempts):
            a, b = self.pose(poses, start, 55, tries=24), self.pose(poses, end, 55, tries=24)
            if a is None or b is None:
                continue
            middle = (a + b) / 2
            middle[1:4] = self.rng.uniform([-1.5, -0.5, -1.4], [0.3, 1.5, 1.4])
            if free(a, b) or (free(a, middle) and free(middle, b)):
                return True
        return False


def balance(layout, apples=2.5, arm_tip=None):
    """Centre of mass and tipping margin [m] on two wheels and a caster. Every mass is an estimate, not a measurement."""
    ax, ay, az = layout.arm
    crate = np.mean([[(c[0] + c[1]) / 2, (c[2] + c[3]) / 2] for c in layout.crates], axis=0)
    load = np.mean(layout.apples, axis=0) if layout.apples else (*crate, layout.crate_z + 0.055)
    cabin = np.mean(layout.cabin)
    front = max(ax + 0.06, layout.crate_front)
    tip = np.array(arm_tip if arm_tip is not None else (*crate, 0.30))
    parts = [(5.0, (layout.cabin[0] + front) / 2, 0.0, 0.18), (3.0, 0.0, 0.0, layout.wheel[0]),
             (layout.battery, cabin - 0.02, 0.0, layout.cabin_z + 0.07), (1.0, cabin, 0.0, 0.28),
             (1.2 if layout.tray else 0.8, *crate, layout.crate_z + 0.02), (apples, *load), (0.3, ax, ay, az),
             (0.63, (ax + tip[0]) / 2, (ay + tip[1]) / 2, az + 0.13), (0.25 if apples else 0.0, *tip)]
    mass = np.array([part[0] for part in parts])
    centre = mass @ np.array([part[1:] for part in parts]) / mass.sum()
    corners = np.array([(0.0, layout.wheel[1]), layout.caster[:2], (0.0, -layout.wheel[1])])
    middle, margins = corners.mean(0), []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        normal = np.array([b[1] - a[1], a[0] - b[0]]) / np.linalg.norm(b - a)
        margins.append((centre[:2] - a) @ normal * np.sign((middle - a) @ normal))
    margin = float(min(margins))
    return {'mass': float(mass.sum()), 'centre': centre, 'margin': margin,
            'tilt_deg': float(np.degrees(np.arctan2(margin, centre[2]))),
            'drive_share': float(1 - centre[0] / layout.caster[0])}
