"""Pure-Python ground coverage of the camera around a tree (no rclpy).

`camera_footprint` gives the ground polygon seen by the camera, in the base frame (x forward, y left): the
(slightly shrunk) image on the apple plane, between the front of the robot and a largest distance. `CoverageGrid`
discretises the annulus around a trunk where apples can lie and records which cells the camera
has looked at; the mission uses it to skip search points that would add nothing and to leave a
tree once its ground has been seen.
"""
import math
from dataclasses import dataclass

from applepic_navigation.controller import wrap_angle


@dataclass
class CameraParams:
    x: float = -0.095        # m, camera ahead of base_footprint (URDF camera_x)
    z: float = 0.65          # m, camera height (URDF camera_z)
    pitch: float = 0.4887    # rad, tilted down (URDF camera_pitch)
    hfov: float = 1.78       # rad
    width: int = 1280
    height: int = 720
    plane_z: float = 0.04    # m, apple centre height
    margin: float = 0.85     # fraction of the image kept (blobs cut by the border are rejected)
    near: float = 0.38       # m, ahead of base_footprint: closer, the folded arm and the crate hide the ground
    far: float = 2.5         # m, from the camera. It sees the horizon: farther, a small tilt of the robot moves the apple too much


def camera_footprint(cam=None, arc_points=7):
    """Ground polygon [(x, y), ...] seen by the camera, in the base frame.

    Order: far edge from left to right (an arc at `far` from the camera), near right, near left.
    """
    cam = cam or CameraParams()
    side = cam.margin * math.tan(cam.hfov / 2.0)
    height = cam.z - cam.plane_z
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)

    def half_width(ahead):
        """Of the ground in the image, `ahead` m from the camera: an image column is a straight line on the ground."""
        return side * (ahead * c + height * s)
    # Lowest row kept: the ground closer than this is below the image.
    bottom = cam.margin * math.tan(cam.hfov / 2.0) * cam.height / cam.width
    near = max(cam.near - cam.x, height * (c - bottom * s) / (s + bottom * c))
    # The side of the image meets the far circle where ahead^2 + half_width(ahead)^2 = far^2.
    qa, qb, qc = 1 + (side * c) ** 2, 2 * side ** 2 * c * s * height, (side * s * height) ** 2 - cam.far ** 2
    corner = (-qb + math.sqrt(qb ** 2 - 4 * qa * qc)) / (2 * qa)
    if corner <= near:
        raise ValueError('nothing in view between near and far')
    angle = math.atan2(half_width(corner), corner)
    arc = [angle * (1 - 2 * i / (arc_points - 1)) for i in range(arc_points)]
    return ([(cam.x + cam.far * math.cos(a), cam.far * math.sin(a)) for a in arc]
            + [(cam.x + near, -half_width(near)), (cam.x + near, half_width(near))])


def point_in_convex(poly, x, y):
    sign = 0
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        c = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
        if c != 0.0:
            s = 1 if c > 0 else -1
            if sign and s != sign:
                return False
            sign = s
    return True


class CoverageGrid:
    """Cells of the annulus r_min..r_max around `center`, marked once seen by the camera.

    With `looks` = 2, a cell must be seen from two directions at least `look_turn` rad apart: grass can hide an apple from
    one side, and a half-green one may show its red on the other side only.
    """

    def __init__(self, center, r_min=0.4, r_max=1.7, resolution=0.1, footprint=None,
                 trunk_radius=0.15, looks=1, look_turn=1.2):
        self.looks, self.look_turn = looks, look_turn
        self.center = tuple(center)
        self.footprint = footprint or camera_footprint()
        self.trunk_radius = trunk_radius
        self.r_max = r_max
        self.reach = max(math.hypot(x, y) for x, y in self.footprint)
        cx, cy = self.center
        n = int(math.ceil(r_max / resolution))
        self.cells = []
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                x, y = i * resolution, j * resolution
                if r_min <= math.hypot(x, y) <= r_max:
                    self.cells.append((cx + x, cy + y))
        self.bearings = [[] for _ in self.cells]      # of the camera, for each look that counts

    def visible(self, pose):
        """Indices of the cells inside the camera footprint at `pose` (x, y, yaw)."""
        x, y, yaw = pose
        if math.dist((x, y), self.center) > self.reach + self.r_max:
            return []
        c, s = math.cos(yaw), math.sin(yaw)
        # Cells hidden behind the trunk: farther than it, within its angular half-width.
        tdx, tdy = self.center[0] - x, self.center[1] - y
        tdist = math.hypot(tdx, tdy)
        out = []
        for k, (px, py) in enumerate(self.cells):
            dx, dy = px - x, py - y
            if dx * dx + dy * dy > self.reach * self.reach:
                continue
            if not point_in_convex(self.footprint, dx * c + dy * s, -dx * s + dy * c):
                continue
            if tdist > self.trunk_radius:
                along = (dx * tdx + dy * tdy) / tdist
                if along > tdist and abs(dx * tdy - dy * tdx) / tdist < self.trunk_radius:
                    continue
            out.append(k)
        return out

    def _new_looks(self, pose):
        """[(cell, bearing of the camera)] a view from `pose` would add."""
        out = []
        for k in self.visible(pose):
            known = self.bearings[k]
            if len(known) == self.looks:
                continue
            bearing = math.atan2(pose[1] - self.cells[k][1], pose[0] - self.cells[k][0])
            if all(abs(wrap_angle(bearing - b)) >= self.look_turn for b in known):
                out.append((k, bearing))
        return out

    def gain(self, pose):
        """What a view from `pose` would add to `fraction`."""
        return len(self._new_looks(pose)) / (self.looks * len(self.cells))

    def mark(self, pose):
        """Record the view from `pose`; return what it adds to `fraction`."""
        new = self._new_looks(pose)
        for k, bearing in new:
            self.bearings[k].append(bearing)
        return len(new) / (self.looks * len(self.cells))

    @property
    def fraction(self):
        """Part of the looks done (of the cells seen, with one look per cell)."""
        return sum(map(len, self.bearings)) / (self.looks * len(self.cells))
