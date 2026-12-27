"""Pure-Python motion helpers shared by the mission states (no rclpy)."""
from dataclasses import dataclass

from applepic_navigation.controller import compute_command, wrap_angle


@dataclass
class FaceParams:
    face_tolerance: float = 0.1     # rad
    face_gain: float = 2.0          # 1/s
    max_face_rate: float = 1.2      # rad/s


def face_rate(yaw, heading, params):
    """Rotation rate in place towards `heading`, None once facing it."""
    err = wrap_angle(heading - yaw)
    if abs(err) <= params.face_tolerance:
        return None
    return max(-params.max_face_rate, min(params.max_face_rate, params.face_gain * err))


def follow_path(pose, path, nav):
    """Drive along the (x, y) waypoints of `path`, removing those reached; return
    (linear, angular, arrived)."""
    while path:
        v, w, reached = compute_command(*pose, *path[0], nav)
        if not reached:
            return v, w, False
        path.pop(0)
    return 0.0, 0.0, True
