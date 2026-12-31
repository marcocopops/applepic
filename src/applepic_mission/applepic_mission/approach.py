"""Pure-Python approach controller: stop with a target at a fixed place in front of the robot.

That place is the middle of the ground square where the arm picks, `ahead` m ahead of the base and `left` m to its left.
The robot rotates in place until driving straight would bring the target there, then creeps forward (steering); it backs
up if it went too far. A target beside or under the chassis is first driven away from: rotating over it would run a
wheel or the rear caster onto the apple.
"""
import math
from dataclasses import dataclass

from applepic_navigation.controller import wrap_angle
from applepic_navigation.route import segment_clearance


@dataclass
class ApproachParams:
    # Near the middle of the pick zone of the arm, far from its edges where more picks fail (80 of 86 worked here in Gazebo).
    # Closer than 0.30 m the crate hides the apple from the head camera.
    ahead: float = 0.31            # m
    left: float = 0.05             # m
    max_linear: float = 0.25       # m/s
    min_linear: float = 0.04       # m/s
    max_angular: float = 0.8       # rad/s
    k_linear: float = 0.8          # 1/s
    k_angular: float = 2.0         # 1/s
    rotate_threshold: float = 0.2  # rad: above this, rotate in place
    tolerance: float = 0.03        # m, distance between the target and its place considered reached
    ahead_tolerance: float = 0.008  # m, and remaining travel below which the robot stops
    turn_distance: float = 0.50    # m, a closer target could be hit by the robot rotating in place
    backup_linear: float = 0.15    # m/s, backing away from a target too close to turn toward


@dataclass
class ClearanceParams:
    trunk_path_clearance: float = 0.5   # m, base path to an apple vs trunk axis (half width 0.32, trunk 0.10)
    trunk_stop_clearance: float = 0.66  # m, base stop point vs trunk axis (the rear corners turn at 0.51 m)
    approach_slack: float = 0.05        # m, less of each clearance is accepted for an approach under way


def _clip(v, limit):
    return max(-limit, min(limit, v))


def _offset(x, y, yaw, tx, ty, params):
    """The target seen from its place in front of the robot: (ahead, left)."""
    c, s, dx, dy = math.cos(yaw), math.sin(yaw), tx - x, ty - y
    return c * dx + s * dy - params.ahead, -s * dx + c * dy - params.left


def pick_error(x, y, yaw, tx, ty, params=ApproachParams()):
    """Distance between the target and its place in front of the robot."""
    return math.hypot(*_offset(x, y, yaw, tx, ty, params))


def _side_angle(dist, params):
    """Bearing of a target at `dist` that ends at `left` when the robot drives straight."""
    return math.asin(min(1.0, params.left / dist))


def approach_command(x, y, yaw, tx, ty, params=ApproachParams()):
    """Return (linear, angular, reached) to bring the target (tx, ty) to the pick zone."""
    ahead, left = _offset(x, y, yaw, tx, ty, params)
    if math.hypot(ahead, left) < params.tolerance and abs(ahead) < params.ahead_tolerance:
        return 0.0, 0.0, True
    dx, dy = tx - x, ty - y
    dist = math.hypot(dx, dy)
    bearing = wrap_angle(math.atan2(dy, dx) - yaw)
    if dist < 0.5 * params.ahead:
        # Target is under the chassis (should not happen): just back up straight.
        return -params.backup_linear, 0.0, False
    along = math.sqrt(dist ** 2 - params.left ** 2) - params.ahead     # remaining travel; < 0: too far
    err = wrap_angle(bearing - _side_angle(dist, params))
    angular = _clip(params.k_angular * err, params.max_angular)
    if abs(err) > params.rotate_threshold:
        if dist < params.turn_distance:
            # Too close to turn toward: drive straight away from it first (backward if it is in
            # front of the base, forward if behind).
            return math.copysign(params.backup_linear, -math.cos(bearing)), 0.0, False
        return 0.0, angular, False
    speed = min(params.max_linear, params.k_linear * abs(along))
    speed = max(speed, params.min_linear)
    linear = math.copysign(speed, along) * math.cos(err)
    return linear, angular, False


def approach_stop(xy, target, params=ApproachParams()):
    """Where the base stops when it drives straight from xy to bring `target` to the pick zone; None if
    the target is too close for that."""
    (x, y), (tx, ty) = xy, target
    d = math.hypot(tx - x, ty - y)
    if d <= params.left:
        return None
    heading = math.atan2(ty - y, tx - x) - _side_angle(d, params)
    along = math.sqrt(d ** 2 - params.left ** 2) - params.ahead
    return x + along * math.cos(heading), y + along * math.sin(heading)


def turned_to(x, y, yaw, tx, ty, params=ApproachParams()):
    """True once the robot only has to drive straight to bring the target to the pick zone."""
    dist = math.hypot(tx - x, ty - y)
    err = wrap_angle(math.atan2(ty - y, tx - x) - yaw - _side_angle(max(dist, 1e-6), params))
    return abs(err) <= params.rotate_threshold


def approach_is_clear(xy, stop, trunk, obstacles, params, slack=0.0):
    """True if the straight move xy -> stop keeps the base off the trunk and the known obstacles, within `slack` m.

    `params` has the fields of ClearanceParams and BumpParams.
    """
    return (math.dist(stop, trunk) >= params.trunk_stop_clearance - slack
            and segment_clearance(xy, stop, [trunk]) >= params.trunk_path_clearance - slack
            and segment_clearance(xy, stop, obstacles) >= params.bump_pick_clearance - slack)
