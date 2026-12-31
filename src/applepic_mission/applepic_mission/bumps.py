"""Pure-Python bump handling (no rclpy): escape, obstacle memory, trees out of reach.

A bump (the pose estimate led the robot into a trunk) makes the robot drive back, or forward if it
still touches something or was held, then pivot. Held: a straight move that turned the robot or hardly moved it. The bumper does
not feel a trunk behind a wheel, around which the robot would turn for ever (D46). A bump away from any trunk reveals an unknown obstacle: the
edge of the chassis facing the direction of travel touched it, somewhere along its width, so three
points of that edge are remembered for the whole mission. `BumpEscape` does this; the mission
decides what to do with the interrupted apple, view or move.

`TreeTour` gives the order of the trees: one that cannot be reached because of bumps is put off to
the end of the loop, then left out.
"""
import math
from dataclasses import dataclass

from applepic_navigation.controller import wrap_angle


@dataclass
class BumpParams:
    escape_speed: float = 0.2       # m/s, driving away from a bump
    escape_time: float = 3.0        # s, then the robot checks that it is free; far enough to turn (bump_clearance)
    escape_turn: float = 0.3        # rad, turned more than this on a straight escape: something holds the robot
    escape_moved: float = 0.5       # part of the distance of a straight escape under which something holds it
    bump_memory: float = 0.3        # s, a contact this recent means the robot is touching something
    bump_front: float = 0.18        # m, base origin to the front of the chassis
    bump_rear: float = 0.44         # m, base origin to the rear of the chassis
    bump_half_width: float = 0.315  # m, half width of the bumper (the contact is somewhere along it)
    bump_clearance: float = 0.7     # m, base path vs contact point (0.51 = pivot radius of the chassis)
    bump_pick_clearance: float = 0.55  # m, same for a straight approach to an apple
    bump_merge: float = 0.1         # m, a contact this close to a known one is the same point
    bump_trunk_gate: float = 0.5    # m, a contact this close to a trunk axis is that trunk
    max_goto_bumps: int = 8         # bumps on the way to a tree before putting it off to the end of
                                    # the loop, then leaving it out if that happens again


class BumpEscape:
    """Escape manoeuvre and memory of the obstacles hit. `params` has the fields of BumpParams."""

    def __init__(self, params, trees, turn_rate):
        self.p = params
        self.trees = trees
        self.turn_rate = turn_rate  # rad/s, pivot when blocked both ways
        self.obstacles = []         # (x, y) contact points with what the map does not know
        self.last_bump = None
        self.until = None           # end of the current leg, None when not escaping
        self.flips = 0
        self.leg_from = None        # pose at the start of the current leg
        self.hit = None             # contact point of the last escape, None if it was a trunk
        self.tried = set()          # tracks and views already given one more try after a bump

    @property
    def active(self):
        return self.until is not None

    def on_bump(self, now):
        self.last_bump = now

    def touching(self, now):
        return self.last_bump is not None and now - self.last_bump <= self.p.bump_memory

    def blocked(self, xy):
        """True if the base standing at xy would be too close to a known obstacle."""
        return any(math.dist(o, xy[:2]) < self.p.bump_clearance for o in self.obstacles)

    def transform(self, fn):
        """Move every obstacle by fn((x, y)) -> (x, y), like the apple tracks."""
        self.obstacles = [tuple(fn(o)) for o in self.obstacles]

    def start(self, pose, last_v, now):
        """Start escaping from the contact made at `pose` while driving at `last_v` m/s; return
        True if it reveals a new obstacle."""
        self.hit, new = self._remember(pose, last_v)
        self.flips, self.leg_from = 0, pose
        self.until = now + self.p.escape_time
        return new

    def _held(self, pose):
        """True if the straight leg that ends at `pose` did not go straight, or not far."""
        (x, y, yaw), leg = self.leg_from, self.p.escape_speed * self.p.escape_time
        return self.flips % 3 != 2 and (abs(wrap_angle(pose[2] - yaw)) > self.p.escape_turn
                                        or math.dist(pose[:2], (x, y)) < self.p.escape_moved * leg)

    def step(self, pose, now):
        """(linear, angular) command of the escape under way, None once the robot is free."""
        if now >= self.until:
            if not self.touching(now) and not self._held(pose):
                self.until = None
                return None
            self.flips, self.leg_from = self.flips + 1, pose      # blocked this way too
            self.until = now + self.p.escape_time
        phase = self.flips % 3             # back, forward, then pivot to change the angle
        if phase == 2:
            return 0.0, self.turn_rate
        return (-1.0 if phase == 0 else 1.0) * self.p.escape_speed, 0.0

    def retry(self, key):
        """True, once per `key` (track id or view), if what was hit can be avoided: not a trunk."""
        if self.hit is None or key in self.tried:
            return False
        self.tried.add(key)
        return True

    def where(self):
        """Position of the last contact for the status messages, '' if unknown or a trunk."""
        return '' if self.hit is None else f' at ({self.hit[0]:.2f}, {self.hit[1]:.2f})'

    def _remember(self, pose, last_v):
        """Remember the bumper edge that hit something; return (its middle, is it new). The middle
        is None if it is a trunk or when pivoting (no direction: the contact can be anywhere around
        the chassis).
        """
        if abs(last_v) < 0.01:
            return None, False
        x, y, yaw = pose
        reach = self.p.bump_front if last_v > 0.0 else -self.p.bump_rear
        c, s = math.cos(yaw), math.sin(yaw)
        middle = (x + reach * c, y + reach * s)
        half = self.p.bump_half_width
        edge = [middle, (middle[0] - half * s, middle[1] + half * c),
                (middle[0] + half * s, middle[1] - half * c)]
        if any(math.dist(p, t) < self.p.bump_trunk_gate for p in edge for t in self.trees):
            return None, False
        new = [p for p in edge if all(math.dist(p, o) >= self.p.bump_merge for o in self.obstacles)]
        self.obstacles.extend(new)
        return middle, middle in new


class TreeTour:
    """Order of the trees in a loop; trees put off come back at the end, once."""

    def __init__(self, n_trees):
        self.n = n_trees
        self.tree = 0
        self.furthest = 0           # the loop goes on from there after a put off tree
        self.put_off = []           # trees to come back to at the end of the loop
        self.retried = set()        # trees already put off once in this loop

    def restart(self):
        self.tree = self.furthest = 0
        self.retried = set()

    def advance(self):
        """Go to the next tree; return False (staying on the last one) if none is left."""
        self.tree = self.furthest = max(self.tree, self.furthest) + 1
        if self.tree < self.n:
            return True
        if self.put_off:
            self.tree = self.put_off.pop(0)
            return True
        self.tree = self.n - 1
        return False

    def try_later(self):
        """Put the current tree off; return False if it already was (to be left out)."""
        if self.tree in self.retried:
            return False
        self.retried.add(self.tree)
        self.put_off.append(self.tree)
        return True
