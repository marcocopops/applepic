"""Grass over the whole apple ring, one mesh per tree and shade (no ROS here). Seen by the cameras, driven through."""
import math

import numpy as np

from applepic_gazebo.apple_shape import vertex_normals

SHADES = {'fresh': (0.20, 0.42, 0.10), 'dark': (0.11, 0.30, 0.07), 'dry': (0.50, 0.46, 0.22)}
SHARES = (0.5, 0.38, 0.12)


def lawn_blades(seed, center, lawn, tufts=()):
    """Blades (n, 6): x, y, height, yaw, bend, shade number, around `center`.

    `lawn`: density [blades/m2], ring [m], height [m] of the mown parts, tall [m] and tall_share of the patches left uncut.
    `tufts`: (x, y) of extra tufts of tall grass, as (blades per tuft, radius, height range, positions).
    """
    rng = np.random.default_rng(seed)
    r0, r1 = lawn['ring']
    count = int(lawn['density'] * math.pi * (r1**2 - r0**2))
    r, turn = np.sqrt(rng.uniform(r0**2, r1**2, count)), rng.uniform(0, 2 * np.pi, count)
    x, y = r * np.cos(turn), r * np.sin(turn)
    # Patches: sum of a few waves, cut so that the wanted share of the ground is above
    waves = rng.normal(0, 5.0, (6, 2))
    field = np.cos(np.outer(x, waves[:, 0]) + np.outer(y, waves[:, 1]) + rng.uniform(0, 2 * np.pi, 6)).sum(axis=1)
    tall = field > np.quantile(field, 1 - lawn['tall_share'])
    height = np.where(tall, rng.uniform(*lawn['tall'], count), rng.uniform(*lawn['height'], count))
    parts = [np.stack([x + center[0], y + center[1], height], axis=1)]
    if tufts:
        blades, radius, heights, places = tufts
        for px, py in places:
            r, turn = radius * np.sqrt(rng.random(blades)), rng.uniform(0, 2 * np.pi, blades)
            tuft = np.stack([px + r * np.cos(turn), py + r * np.sin(turn), rng.uniform(*heights, blades)], axis=1)
            parts.append(tuft[np.hypot(tuft[:, 0] - center[0], tuft[:, 1] - center[1]) >= r0])
    blades = np.concatenate(parts)
    n = len(blades)
    return np.column_stack([blades, rng.uniform(0, 2 * np.pi, n), rng.uniform(0.1, 0.6, n), rng.choice(len(SHADES), n, p=SHARES)])


def lawn_mesh(blades, width):
    """Vertices, normals, picture coordinates, triangles: each blade is bent, in two parts, narrower at the top."""
    x, y, h, yaw, bend = blades[:, :5].T
    across = np.stack([np.cos(yaw), np.sin(yaw), 0 * yaw], axis=1) * width / 2
    ahead = np.stack([-np.sin(yaw), np.cos(yaw), 0 * yaw], axis=1)
    foot = np.stack([x, y, 0 * x], axis=1)
    up = np.array([0, 0, 1.0])
    middle = foot + 0.55 * h[:, None] * up + (0.25 * bend * h)[:, None] * ahead
    tip = foot + h[:, None] * up + (bend * h)[:, None] * ahead
    vertices = np.stack([foot - across, foot + across, middle + 0.8 * across, middle - 0.8 * across, tip], axis=1)
    faces = np.array([[0, 1, 2], [0, 2, 3], [3, 2, 4]])[None] + 5 * np.arange(len(blades))[:, None, None]
    vertices, faces = vertices.reshape(-1, 3), faces.reshape(-1, 3)
    # Light from above on both sides of a blade: normals halfway to the sky
    normals = vertex_normals(vertices, faces) + 1.5 * up
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return vertices, normals, np.zeros((len(vertices), 2)), faces
