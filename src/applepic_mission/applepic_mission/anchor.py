"""Pure-Python ANCHOR manoeuvre (no rclpy), optional, for a coarse GPS.

A pose error would shift the search around the tree, so on arrival the robot first faces the trunk
and creeps towards it until the localization reports a trunk fix (the trunk foot is just out of the
camera view from the search circle), then looks to both sides.
"""
import math
from dataclasses import dataclass

from applepic_mission.motion import face_rate


@dataclass
class AnchorParams:
    anchor: bool = False            # get a trunk fix on arrival at each tree (ANCHOR state)
    anchor_speed: float = 0.2       # m/s
    anchor_travel: float = 1.2      # m, longest creep towards the trunk
    anchor_stop: float = 0.7        # m, estimated distance to the trunk axis where the creep ends
    anchor_scan: float = 0.8        # rad, look this much to each side after the creep


class TrunkAnchor:
    """`params` has the fields of AnchorParams and FaceParams."""

    def __init__(self, params):
        self.p = params
        self.start()

    def start(self):
        self.fixed = False          # set by the mission on a trunk fix
        self.origin = None          # where the creep started
        self.scan = None            # headings still to look at once the creep is over

    def step(self, pose, trunk):
        """(linear, angular) command, None once there is a trunk fix or nothing left to try."""
        if self.fixed:
            return None
        x, y, yaw = pose
        if self.origin is None:
            w = face_rate(yaw, math.atan2(trunk[1] - y, trunk[0] - x), self.p)
            if w is not None:
                return 0.0, w
            self.origin = (x, y)
        if self.scan is None:
            if (math.dist(self.origin, (x, y)) < self.p.anchor_travel
                    and math.dist((x, y), trunk) > self.p.anchor_stop):
                return self.p.anchor_speed, 0.0
            self.scan = [yaw + self.p.anchor_scan, yaw - self.p.anchor_scan]
        while self.scan:
            w = face_rate(yaw, self.scan[0], self.p)
            if w is not None:
                return 0.0, w
            self.scan.pop(0)
        return None
