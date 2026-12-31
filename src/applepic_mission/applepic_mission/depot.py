"""The depot: where each apple goes on the ground, and the drive of the robot while the arm empties the crate (no rclpy).

One continuous carpet of apples in rows of three (choice of the human, D49). The robot comes from the orchard, drives straight along the middle line, stops with the first free
rows in front of it, and backs off by two rows when they are full. It leaves in reverse. So it always stays on the orchard side of the carpet and never drives over it.
Depot frame: origin in the middle of the marked area, x towards the orchard (away from the carpet), y left of x; the robot faces -x.
"""
import math
from dataclasses import dataclass, field

from applepic_mission.motion import FaceParams, face_rate, follow_path
from applepic_navigation.controller import ControllerParams, wrap_angle


@dataclass
class DepotParams(FaceParams):
    size: tuple = (1.5, 0.9)            # m, marked area
    first: float = -0.64                # m, x of the first row
    rows: int = 12
    pitch: float = 0.115                # m, between two rows
    across: tuple = (0.015, -0.095, 0.125)  # m, places of a row in the robot frame (y), the middle first; the arm still reaches them 2 cm aside
    reach: float = 0.365                # m, from the robot to the first of the two rows it fills (robot frame)
    entry: float = 1.85                 # m, x where the robot turns towards the carpet, and where it backs off to
    linear: float = 0.25                # m/s
    slow: float = 0.03                  # m/s
    tolerance: float = 0.01             # m, along the line
    k_offset: float = 25.0              # rad/s per m of offset at 1 m/s
    k_heading: float = 2.5              # 1/s
    max_angular: float = 0.5            # rad/s
    settle: float = 1.0                 # s, stopped before the arm moves
    stops: int = 5                      # at most, per trip


@dataclass
class Carpet:
    """Places in the frame of the depot, filled ones first."""

    p: DepotParams = field(default_factory=DepotParams)
    laid: list = field(default_factory=list)            # (x, y) where apples were put down
    used: set = field(default_factory=set)              # (row, place)

    def spot(self, row, place):
        return self.p.first + self.p.pitch * row, -self.p.across[place]

    def free(self):
        """[(row, place)] of the next two rows with room, the farthest from the robot first."""
        rows = [r for r in range(self.p.rows) if any((r, k) not in self.used for k in range(len(self.p.across)))]
        return [(r, k) for r in range(rows[0], min(rows[0] + 2, self.p.rows)) for k in range(len(self.p.across)) if (r, k) not in self.used] if rows else []

    def stop(self):
        """x of the robot to fill the next rows, None when the carpet is full."""
        free = self.free()
        return self.p.first + self.p.pitch * free[0][0] + self.p.reach if free else None


def on_area(depot, place, p=DepotParams()):
    """True for an apple (x, y, z) that lies on the ground of the marked area, seen from the orchard side (+x)."""
    return abs(place[0] - depot[0]) < p.size[0] / 2 and abs(place[1] - depot[1]) < p.size[1] / 2 and place[2] < 0.12


class DepotRun:
    """One emptying: `step(pose, now)` returns (v, w); while `request` is set the arm has to work, then `on_arm_done`. Ends with `done`."""

    def __init__(self, depot, heading, carpet, in_crate=0, nav=None):
        """`depot`: (x, y) in the map. `heading`: from the depot towards the orchard, map frame [rad]."""
        self.depot, self.heading, self.carpet, self.p = tuple(depot), heading, carpet, carpet.p
        self.nav, self.in_crate = nav or ControllerParams(), in_crate
        self.moved = self.dropped = self.stopped = 0
        self.left, self.message = in_crate, ''
        self.request, self.done, self.phase, self.since = None, False, 'come', None
        self.path = [self.to_map(self.p.entry, 0.0)]

    def to_map(self, x, y):
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.depot[0] + c * x - s * y, self.depot[1] + s * x + c * y

    def from_map(self, pose):
        """x, y in the depot frame, and heading of the robot from its way along the line (0: facing the carpet)."""
        dx, dy = pose[0] - self.depot[0], pose[1] - self.depot[1]
        c, s = math.cos(self.heading), math.sin(self.heading)
        return c * dx + s * dy, -s * dx + c * dy, wrap_angle(pose[2] - self.heading - math.pi)

    def _line(self, pose, goal):
        """Along the middle line to x = `goal`, forwards or backwards; None when there."""
        x, y, turn = self.from_map(pose)
        ahead = x - goal                    # the robot faces -x
        if abs(ahead) < self.p.tolerance:
            return None
        v = math.copysign(min(self.p.linear, max(self.p.slow, 0.8 * abs(ahead))), ahead)
        # `y` is on the left of the depot frame, so on the right of the robot
        w = self.p.k_offset * v * y - self.p.k_heading * turn
        return v, max(-self.p.max_angular, min(self.p.max_angular, w))

    def step(self, pose, now):
        if self.phase == 'come':
            v, w, arrived = follow_path(pose, self.path, self.nav)
            if not arrived:
                return v, w
            self.phase = 'face'
        if self.phase == 'face':
            w = face_rate(pose[2], self.heading + math.pi, self.p)
            if w is not None:
                return 0.0, w
            self.phase = 'line'
        if self.phase == 'line':
            goal = self.carpet.stop()
            if goal is None:
                self.phase, self.message = 'leave', 'no room left at the depot'
                return 0.0, 0.0
            command = self._line(pose, goal)
            if command is not None:
                return command
            self.phase, self.since = 'settle', now
        if self.phase == 'settle' and now - self.since >= self.p.settle:
            self.phase, self.places = 'arm', self.carpet.free()
            x, y, turn = self.from_map(pose)
            c, s = math.cos(turn), math.sin(turn)

            def seen(px, py):
                """Robot frame of a place of the depot frame."""
                a, b = x - px, y - py
                return c * a + s * b, -s * a + c * b
            self.seen_from = x, y, turn
            self.request = dict(spots=[seen(*self.carpet.spot(*k)) for k in self.places], laid=[seen(*p) for p in self.carpet.laid],
                                in_crate=max(0, self.in_crate - self.moved - self.dropped), again=self.stopped > 0)
        if self.phase == 'leave':
            command = self._line(pose, self.p.entry)
            if command is not None:
                return command
            self.done = True
        return 0.0, 0.0

    def on_arm_done(self, used, left, dropped=0, message=''):
        """`used`: numbers of the places filled, in the order of `request['spots']`. `left`: apples still in the crate."""
        if message == 'no place left':          # those that stay free are out of reach
            self.carpet.used.update(self.places)
        for k in used:
            self.carpet.used.add(self.places[k])
            self.carpet.laid.append(self.carpet.spot(*self.places[k]))
        self.request = None
        self.moved, self.dropped, self.left, self.message = self.moved + len(used), self.dropped + dropped, left, message
        self.stopped += 1
        self.phase = 'line' if left and used and self.stopped < self.p.stops else 'leave'
