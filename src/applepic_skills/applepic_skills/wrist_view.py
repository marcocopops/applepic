"""Place and size of an apple on the ground, from one picture of the wrist camera (no ROS here).

The outline of a sphere is a cone around the ray to its centre, wherever it is in the picture. Every ray r of the outline
gives r . n = 1, with n = axis / cos(half angle): a linear fit, which a part of the outline is enough for. Then the apple lies on
the ground: its centre is as high as its radius, which gives the distance.
"""
import cv2
import numpy as np

from applepic_perception.detector import HsvParams, red_mask

EDGE = 3                 # px, an outline this close to the edge of the picture is a cut, not the apple
MIN_ANGLE = np.radians(100)      # part of the outline that must be seen
JOIN = 9                 # px, blades of grass in front of an apple cut it in pieces: this joins them again


def fit_cone(rays):
    """Axis and half angle of the cone through unit vectors, and the largest error [rad]."""
    n = np.linalg.lstsq(rays, np.ones(len(rays)), rcond=None)[0]
    length = np.linalg.norm(n)
    axis, half = n / length, np.arccos(min(1.0, 1 / length))
    return axis, half, float(np.abs(np.arccos(np.clip(rays @ axis, -1, 1)) - half).max())


def apples_on_ground(bgr, k, origin, rotation, fingers=None, ground=0.0):
    """[(centre x, y, z, radius)] of the red spheres that lie on the plane z = `ground`.

    `k`: focal lengths and centre of the picture (fx, fy, cx, cy). `origin`, `rotation`: optical frame of the camera in the robot
    frame. `fingers`: line of the picture [px] below which the fingers may hide the apple.
    """
    fx, fy, cx, cy = k
    mask = red_mask(bgr, HsvParams(close_kernel=JOIN))
    height, width = mask.shape
    bottom = height if fingers is None else fingers
    mask[bottom:] = 0
    found = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        if cv2.contourArea(contour) < 400:
            continue
        points = contour[:, 0].astype(float)
        whole = ((points[:, 0] > EDGE) & (points[:, 0] < width - 1 - EDGE)
                 & (points[:, 1] > EDGE) & (points[:, 1] < bottom - 1 - EDGE))
        points = points[whole]
        if len(points) < 30:
            continue
        rays = np.stack([(points[:, 0] - cx) / fx, (points[:, 1] - cy) / fy, np.ones(len(points))], axis=1)
        rays /= np.linalg.norm(rays, axis=1)[:, None]
        axis, half, _ = fit_cone(rays)
        error = np.abs(np.arccos(np.clip(rays @ axis, -1, 1)) - half)
        keep = error <= max(3 * np.median(error), 0.004)          # grass or another apple in front of a part of it
        if keep.sum() < 30:
            continue
        axis, half, error = fit_cone(rays[keep])
        side = np.cross(axis, [0.0, 1.0, 0.0])
        side /= np.linalg.norm(side)
        turn = np.sort(np.arctan2(rays[keep] @ np.cross(axis, side), rays[keep] @ side))
        gap = np.diff(np.append(turn, turn[0] + 2 * np.pi)).max()
        if 2 * np.pi - gap < MIN_ANGLE or half < 0.02:
            continue
        direction = rotation @ axis
        if direction[2] > -0.1:
            continue
        distance = (origin[2] - ground) / (np.sin(half) - direction[2])
        found.append((*(origin + distance * direction), distance * np.sin(half)))
    return found


def nearest(apples, place, gate):
    """The apple nearest to `place` (x, y), None when it is farther than `gate`."""
    best = min(apples, key=lambda a: np.hypot(a[0] - place[0], a[1] - place[1]), default=None)
    return best if best is not None and np.hypot(best[0] - place[0], best[1] - place[1]) <= gate else None
