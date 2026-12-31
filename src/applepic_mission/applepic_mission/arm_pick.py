"""Pure-Python bookkeeping of a pick by the arm, once the robot stands in front of the apple (no rclpy).

The robot first looks at the apple again, standing still: this gives the arm a better position than the one seen from
afar, and shows the apples that are no longer there. An apple that disappears twice at the same place may be hidden by
the robot: the arm then goes and looks with its own camera. Then `goal` is set: the caller has the arm pick there, and calls
`done` when the arm is folded again. Detections are useless in between: the camera sees the apple in the gripper.
"""
import math
from dataclasses import dataclass

from applepic_mission.approach import approach_command, pick_error


@dataclass
class ArmParams:
    settle_time: float = 0.3        # s, standing still before looking
    confirm_views: int = 5          # detections averaged into the position given to the arm
    confirm_timeout: float = 1.5    # s, the apple is no longer there if not seen by then
    confirm_gate: float = 0.12      # m, from the expected place (apples are at least 0.15 m apart)
    reach_margin: float = 0.06      # m, farthest from the place of ApproachParams (the zone goes 0.08 m further)
    max_misses: int = 3             # picks missed at the same place before giving up the apple
    miss_gate: float = 0.15         # m, same place


class ArmPick:

    def __init__(self, params):
        self.p = params
        self.goal = None            # map (x, y) of the apple the arm is picking
        self.free_at = -math.inf    # time the arm was last folded: older images may show it
        self.misses = []            # places of the missed picks
        self.vanished = []          # places where the apple was not seen from close
        self.stop_looking()

    @property
    def busy(self):
        return self.goal is not None

    def stop_looking(self):
        self.since, self.seen = None, []

    def look(self, now):
        """The robot stands in front of the apple."""
        self.since, self.seen = now, []

    def on_detections(self, points, expected, stamp):
        if self.since is None or stamp < self.since + self.p.settle_time:
            return
        near = min(points, key=lambda p: math.dist(p, expected), default=None)
        if near is not None and math.dist(near, expected) <= self.p.confirm_gate:
            self.seen.append(near)

    def position(self):
        """Where the apple is, None as long as it was not seen enough."""
        if len(self.seen) < self.p.confirm_views:
            return None
        return tuple(sum(axis) / len(self.seen) for axis in zip(*self.seen))

    def gone(self, now):
        return now - self.since > self.p.settle_time + self.p.confirm_timeout

    def step(self, pose, track, approach, now):
        """Velocity command that brings `track` to the pick zone; sets `goal` once there. None: the apple is gone."""
        if self.since is None:
            v, w, reached = approach_command(*pose, track.x, track.y, approach)
            if reached:
                self.look(now)
            return v, w
        place = self.position()
        if place is None:
            if not self.gone(now):
                return 0.0, 0.0
            place = track.x, track.y
            if all(math.dist(place, v) > self.p.miss_gate for v in self.vanished):
                self.vanished.append(place)
                return None
        track.x, track.y = place
        if pick_error(*pose, *place, approach) <= self.p.reach_margin:
            self.goal = place
        else:
            self.stop_looking()         # drive again, to the better position
        return 0.0, 0.0

    def done(self, picked, now):
        """The arm is folded. Return True if the apple must be given up."""
        place, self.goal, self.free_at = self.goal, None, now
        self.stop_looking()
        if picked:
            return False
        self.misses.append(place)
        return sum(math.dist(place, m) <= self.p.miss_gate for m in self.misses) >= self.p.max_misses

    def transform(self, fn):
        self.misses = [fn(m) for m in self.misses]
        self.vanished = [fn(v) for v in self.vanished]
        self.seen = [fn(s) for s in self.seen]
