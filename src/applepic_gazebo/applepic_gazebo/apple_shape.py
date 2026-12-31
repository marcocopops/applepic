"""Apples that are all different: size, flattened and lopsided shape, mass, orientation, skin (no ROS here).

The contact shape is a ring of spheres of slightly different sizes and places around the core: Gazebo's default engine treats an
ellipsoid as a sphere, and contacts between meshes are slow and rough. The picture shape is a mesh over the same outline, with the
hollows at the stalk and at the flower, the stalk, and its own painted skin.
"""
from dataclasses import dataclass
import math
import os

import cv2
import numpy as np

RING = 6                    # spheres of the contact shape
STALK_COLOR = (0.24, 0.15, 0.07)
FLESH_RATIO = 0.96          # volume of an apple / ellipsoid of the same size: the hollows


@dataclass(frozen=True)
class AppleShape:
    diameter: float         # m, largest width across the core
    height: float           # m, along the core
    mass: float             # kg
    spheres: tuple          # ((x, y, z, radius), ...) around the centre of mass, core along z
    rpy: tuple              # orientation when it is put on the ground
    skin: str               # key of apples.skins in the config
    paint_seed: int

    @property
    def inertia(self):
        """Principal moments [kg m2] of a full ellipsoid of the same size."""
        a, c = (self.diameter / 2)**2, (self.height / 2)**2
        return self.mass / 5 * (a + c), self.mass / 5 * (a + c), self.mass / 5 * 2 * a

    def rest_height(self, rpy=None):
        """Height of the centre above flat ground when the apple is laid down with this orientation."""
        turn = rotation(self.rpy if rpy is None else rpy)
        return max(r - float(turn[2] @ np.array(center)) for *center, r in self.spheres)


def rotation(rpy):
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _random_rpy(rng):
    """Any orientation, all equally likely."""
    return (rng.uniform(-math.pi, math.pi), math.asin(rng.uniform(-1.0, 1.0)), rng.uniform(-math.pi, math.pi))


def draw_shape(rng, acfg):
    """One apple. `rng`: random.Random. `acfg`: the `apples` part of the config."""
    s = acfg['shape']
    diameter = rng.uniform(*s['diameter'])
    height = diameter * rng.uniform(*s['height_ratio'])
    uneven = s['lopsided']
    ring = []
    for k in range(RING):
        angle = 2 * math.pi * k / RING
        r = height / 2 * (1 + rng.uniform(-uneven, uneven))
        out = (diameter - height) / 2 + height / 2 * rng.uniform(-uneven, uneven)
        ring.append((out * math.cos(angle), out * math.sin(angle), height / 2 * rng.uniform(-uneven, uneven), r))
    ring = np.array(ring)
    ring[:, :3] -= ring[:, :3].mean(axis=0)
    ring *= diameter / _width(ring)
    height = float((ring[:, 2] + ring[:, 3]).max() - (ring[:, 2] - ring[:, 3]).min())
    mass = s['density'] * FLESH_RATIO * math.pi / 6 * diameter**2 * height
    skins = acfg['skins']
    names = list(skins)
    skin = rng.choices(names, [skins[n].get('weight', 1.0) for n in names])[0]
    return AppleShape(round(diameter, 4), round(height, 4), round(mass, 4),
                      tuple(tuple(round(float(v), 5) for v in sphere) for sphere in ring),
                      tuple(round(v, 4) for v in _random_rpy(rng)), skin, rng.randrange(2**31))


def _width(ring):
    """Largest width across the core."""
    angles = np.linspace(0, np.pi, 90, endpoint=False)
    along = ring[:, 0, None] * np.cos(angles) + ring[:, 1, None] * np.sin(angles)
    return float(((along + ring[:, 3, None]).max(0) - (along - ring[:, 3, None]).min(0)).max())


def apple_mesh(shape, around=40, along=26):
    """Vertices, normals, picture coordinates and triangles of one apple with its stalk."""
    ring = np.array(shape.spheres)
    turn = np.linspace(0, 2 * np.pi, around + 1)                    # the seam is there twice, for the picture
    place = turn / (2 * np.pi) * RING
    low, part = np.floor(place).astype(int) % RING, place % 1.0
    part = part * part * (3 - 2 * part)
    out, lift, r = (values[low] * (1 - part) + values[(low + 1) % RING] * part for values in (
        np.hypot(ring[:, 0], ring[:, 1]), ring[:, 2], ring[:, 3]))
    lean = np.linspace(-np.pi / 2, np.pi / 2, along)
    inside = np.array([0.0, 0.5])
    # One line from the flower to the stalk, for each angle around the core
    rho = np.concatenate([np.outer(out, inside), out[:, None] + np.outer(r, np.cos(lean)), np.outer(out, inside[::-1])], axis=1)
    side = np.concatenate([-np.ones(2), np.sin(lean), np.ones(2)])
    z = lift[:, None] + np.outer(r, side)
    width = shape.diameter
    z -= 0.11 * shape.height * np.exp(-(rho / (0.17 * width))**2) * (side > 0)
    z += 0.08 * shape.height * np.exp(-(rho / (0.14 * width))**2) * (side < 0)
    points = np.stack([rho * np.cos(turn)[:, None], rho * np.sin(turn)[:, None], z], axis=-1)
    rows = points.shape[1]
    uv = np.stack(np.broadcast_arrays((turn / (2 * np.pi))[:, None], np.linspace(0.0, 0.93, rows)[None]), axis=-1)
    index = np.arange((around + 1) * rows).reshape(around + 1, rows)
    a, b, c, d = index[:-1, :-1], index[1:, :-1], index[1:, 1:], index[:-1, 1:]
    faces = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    vertices, uv = points.reshape(-1, 3), uv.reshape(-1, 2)

    # Stalk: a bent tube with five sides
    rng = np.random.default_rng(shape.paint_seed)
    base = np.array([0.0, 0.0, float(z[:, -1].mean()) - 0.002])
    length, bend, angle = rng.uniform(0.012, 0.022), rng.uniform(0.0, 0.007), rng.uniform(0, 2 * np.pi)
    steps, sides = np.linspace(0, 1, 5), np.linspace(0, 2 * np.pi, 6)
    centers = base + np.stack([bend * steps**2 * np.cos(angle), bend * steps**2 * np.sin(angle), length * steps], axis=-1)
    tube = centers[:, None] + 0.0013 * np.stack([np.cos(sides), np.sin(sides), 0 * sides], axis=-1)
    index = len(vertices) + np.arange(tube.shape[0] * tube.shape[1]).reshape(tube.shape[:2])
    a, b, c, d = index[:-1, :-1], index[:-1, 1:], index[1:, 1:], index[1:, :-1]
    faces = np.concatenate([faces, np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    vertices = np.concatenate([vertices, tube.reshape(-1, 3)])
    uv = np.concatenate([uv, np.tile([0.5, 0.985], (tube.shape[0] * tube.shape[1], 1))])
    return vertices, vertex_normals(vertices, faces), uv, faces


def vertex_normals(vertices, faces):
    """Smooth normals; vertices at the same place (seam, ends of the core) share theirs."""
    corners = vertices[faces]
    flat = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    _, same = np.unique(vertices.round(6), axis=0, return_inverse=True)
    same = same.reshape(-1)
    total = np.zeros((same.max() + 1, 3))
    for corner in range(3):
        np.add.at(total, same[faces[:, corner]], flat)
    normals = total[same]
    return normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)


def _noise(rng, height, width, cells):
    """Smooth noise in 0..1 that closes around the apple. `cells`: (along the core, around it)."""
    coarse = rng.random(cells).astype(np.float32)
    coarse = np.concatenate([coarse, coarse, coarse], axis=1)
    fine = cv2.resize(coarse, (3 * width, height), interpolation=cv2.INTER_CUBIC)[:, width:2 * width]
    return np.clip(fine, 0, 1)


def paint(shape, look, height=128, width=256):
    """Skin of one apple: BGR picture, the core from bottom (flower) to top (stalk)."""
    rng = np.random.default_rng(shape.paint_seed)
    color, under = np.array(look['color'], np.float32), np.array(look.get('under', look['color']), np.float32)
    along = np.linspace(1, 0, height)[:, None]                      # 0 at the flower, 1 at the stalk
    around = np.linspace(0, 2 * np.pi, width, endpoint=False)[None]
    sunny = 0.5 + 0.5 * np.cos(around - rng.uniform(0, 2 * np.pi))  # one side saw more sun
    streaks = _noise(rng, height, width, (3, 60))
    cloud = _noise(rng, height, width, (5, 8))
    cover = look.get('cover', 1.0)
    amount = cover * 1.5 - 0.55 + 0.35 * sunny + look.get('streaks', 0.3) * (streaks - 0.5) * 2 + 0.4 * (cloud - 0.5)
    amount -= 0.5 * np.exp(-((1 - along) / 0.10)**2) + 0.3 * np.exp(-(along / 0.08)**2)     # paler in the hollows
    amount = np.clip(amount, 0, 1)[..., None]
    skin = under * (1 - amount) + color * amount
    skin = skin * (0.88 + 0.24 * _noise(rng, height, width, (6, 12)))[..., None]
    dots = rng.random((height, width)) < 0.006                      # pores
    skin[dots] = skin[dots] * 0.75 + 0.25 * np.array([0.85, 0.75, 0.5])
    skin = skin.astype(np.float32)
    for _ in range(rng.poisson(look.get('blemishes', 1.0))):        # bruises and scab
        size = rng.uniform(4, 16)
        spot = np.zeros((height, width), np.float32)
        middle = (int(rng.integers(20, width - 20)), int(rng.integers(20, height - 30)))
        cv2.ellipse(spot, middle, (int(size), int(size * rng.uniform(0.5, 1.0))), rng.uniform(0, 180), 0, 360, 1.0, -1)
        spot = cv2.GaussianBlur(spot * (0.6 + 0.8 * rng.random((height, width)).astype(np.float32)), (0, 0), 1.2)
        spot = np.clip(spot, 0, 1)[..., None] * rng.uniform(0.6, 0.95)
        skin = skin * (1 - spot) + np.array([0.27, 0.17, 0.08], np.float32) * spot
    skin[:round(0.06 * height)] = STALK_COLOR
    return (255 * np.clip(skin[..., ::-1], 0, 1)).astype(np.uint8)


def write_obj(path, vertices, normals, uv, faces):
    f = faces + 1
    with open(path, 'w', encoding='utf-8') as out:
        np.savetxt(out, vertices, 'v %.5f %.5f %.5f')
        np.savetxt(out, uv, 'vt %.4f %.4f')
        np.savetxt(out, normals, 'vn %.3f %.3f %.3f')
        np.savetxt(out, np.repeat(f, 3, axis=1), 'f %d/%d/%d %d/%d/%d %d/%d/%d')


def write_apple(folder, name, shape, acfg):
    """`<name>.obj` and `<name>.png` in `folder`."""
    write_obj(os.path.join(folder, f'{name}.obj'), *apple_mesh(shape))
    cv2.imwrite(os.path.join(folder, f'{name}.png'), paint(shape, acfg['skins'][shape.skin]))
