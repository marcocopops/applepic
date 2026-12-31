"""What the realistic world looks like, as triangle meshes: one list for every renderer.

"assumed": nobody measured this value in the orchard.
"""
from dataclasses import dataclass

import cv2
import numpy as np
import trimesh

from applepic_gazebo.apple_shape import apple_mesh, paint, vertex_normals
from applepic_gazebo.lawn import lawn_blades, lawn_mesh

from . import ROOT

DOWNLOADS = ROOT / 'sim_newton' / 'downloads'        # scripts/fetch_assets.sh
WAVES = ((0.012, 1.7), (0.006, 0.7), (0.003, 0.25))  # uneven ground: amplitude and length [m], assumed
GRASS_DENSITY = 10000                                # blades/m2, assumed; the lawn of T1 has 3000
GRASS_WIDTH = 0.004


@dataclass
class Material:
    name: str
    color: tuple = (1.0, 1.0, 1.0)
    picture: str = ''       # files; the colour is used without them
    normal: str = ''
    rough: str = ''
    roughness: float = 0.6


@dataclass
class Part:
    name: str
    body: str               # '' : does not move
    vertices: np.ndarray
    normals: np.ndarray
    uv: np.ndarray
    faces: np.ndarray
    material: Material
    offset: np.ndarray = None      # (4, 4) in the body


class Ground:
    """Height of the ground, a sum of waves in random directions; flat (0) on average."""

    def __init__(self, seed=0, waves=WAVES):
        rng = np.random.default_rng(seed)
        self.waves = []
        for amplitude, length in waves:
            for _ in range(4):
                turn = rng.uniform(0, 2 * np.pi)
                k = 2 * np.pi / (length * rng.uniform(0.8, 1.25))
                self.waves.append((amplitude / 2, k * np.cos(turn), k * np.sin(turn), rng.uniform(0, 2 * np.pi)))

    def height(self, x, y):
        return sum((a * np.sin(kx * np.asarray(x) + ky * np.asarray(y) + p) for a, kx, ky, p in self.waves), 0.0 * np.asarray(x))

    def grid(self, center, half, step=0.04):
        """Heights (rows along y, columns along x) over a square, or a rectangle when `half` has two values."""
        x, y = np.meshgrid(*(c + np.linspace(-h, h, round(2 * h / step) + 1) for c, h in zip(center, np.broadcast_to(half, 2))))
        return x, y, self.height(x, y)


def ground_part(ground, center, half, material, tile=1.5):
    x, y, z = ground.grid(center, half)
    vertices = np.stack([x, y, z], -1).reshape(-1, 3)
    i = np.arange(x.size).reshape(x.shape)
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
    faces = np.concatenate([np.stack([a, b, c], -1), np.stack([a, c, d], -1)])
    return Part('ground', '', vertices, vertex_normals(vertices, faces), vertices[:, :2] / tile, faces, material)


def depot_part(ground, center, size=(1.5, 0.9), wide=0.04, lift=0.006):
    """Marks of the depot: a white line painted around the area where the apples go. Only drawn: nothing touches it. Size of `DepotParams`."""
    pieces = []
    (hx, hy), half = np.array(size) / 2, wide / 2
    for middle, reach in (((0, hy), (hx + half, half)), ((0, -hy), (hx + half, half)), ((hx, 0), (half, hy - half)), ((-hx, 0), (half, hy - half))):
        x, y, z = ground.grid(np.add(center, middle), reach, 0.02)
        i = np.arange(x.size).reshape(x.shape)
        a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
        pieces.append((np.stack([x, y, z + lift], -1).reshape(-1, 3), np.zeros((x.size, 2)), np.concatenate([np.stack([a, b, c], -1), np.stack([a, c, d], -1)])))
    vertices, uv, faces = _join(pieces)
    return Part('depot', '', vertices, vertex_normals(vertices, faces), uv, faces, Material('paint', (0.85, 0.85, 0.82), roughness=0.7))


def grass_part(ground, center, half, config, apples, out, seed=0, hole=0.16):
    """Grass of a square, but for a round `hole` in the middle (the trunk). Same patches of mown and tall grass as T1, denser; no blade goes
    through the apples given here."""
    lawn = {**config['grass']['lawn'], 'density': GRASS_DENSITY, 'ring': [hole, half * 1.42]}
    blades = lawn_blades(seed, center, lawn)
    inside = np.abs(blades[:, :2] - center).max(axis=1) < half
    for apple in apples:
        inside &= np.hypot(blades[:, 0] - apple.x, blades[:, 1] - apple.y) > 0.35 * apple.shape.diameter
    blades = blades[inside]
    vertices, normals, _, faces = lawn_mesh(blades, GRASS_WIDTH)
    vertices[:, 2] += np.repeat(ground.height(blades[:, 0], blades[:, 1]), 5) - 0.002
    # Picture: one column per blade colour, dark at the foot, light at the tip
    rng = np.random.default_rng(seed)
    columns = 64
    base = np.array([(0.20, 0.42, 0.10), (0.11, 0.30, 0.07), (0.50, 0.46, 0.22)])
    kinds = np.repeat([0, 1, 2], [32, 24, 8])
    hue = base[kinds] * rng.uniform(0.75, 1.25, (columns, 1)) * rng.uniform(0.9, 1.1, (columns, 3))
    picture = hue[None] * np.linspace(1.15, 0.35, 32)[:, None, None]
    file = out / 'grass.png'
    cv2.imwrite(str(file), (255 * np.clip(picture[..., ::-1], 0, 1)).astype(np.uint8))
    first = np.array([0, 32, 56])[blades[:, 5].astype(int)]
    column = first + rng.integers(0, np.array([32, 24, 8])[blades[:, 5].astype(int)])
    u = np.repeat((column + 0.5) / columns, 5)
    v = np.tile([0.03, 0.03, 0.55, 0.55, 0.97], len(blades))
    return Part(f'grass_{seed}', '', vertices, normals, np.stack([u, v], -1), faces, Material('grass', picture=str(file), roughness=0.55))


def _tube(points, radii, sides, lean=None):
    """Tube along `points`: vertices, uv [m], faces. `lean`(angle, step) changes the radius."""
    angle = np.linspace(0, 2 * np.pi, sides + 1)
    ahead = np.gradient(points, axis=0)
    ahead /= np.linalg.norm(ahead, axis=1, keepdims=True)
    side = np.cross(ahead, [0.31, 0.95, 0.05])
    side /= np.linalg.norm(side, axis=1, keepdims=True)
    up = np.cross(ahead, side)
    r = radii[:, None] * (1 if lean is None else lean(angle[None], np.arange(len(points))[:, None]))
    rings = points[:, None] + r[..., None] * (np.cos(angle)[None, :, None] * side[:, None] + np.sin(angle)[None, :, None] * up[:, None])
    length = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])
    uv = np.stack(np.broadcast_arrays(angle[None] / (2 * np.pi) * max(1, round(2 * np.pi * radii[0] / 0.4)), length[:, None] / 0.4), -1)
    i = np.arange(rings.shape[0] * rings.shape[1]).reshape(rings.shape[:2])
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
    return rings.reshape(-1, 3), uv.reshape(-1, 2), np.concatenate([np.stack([a, b, c], -1), np.stack([a, c, d], -1)])


def _join(pieces):
    vertices, uv, faces, count = [], [], [], 0
    for v, t, f in pieces:
        vertices.append(v), uv.append(t), faces.append(f + count)
        count += len(v)
    return np.concatenate(vertices), np.concatenate(uv), np.concatenate(faces)


def tree_parts(ground, position, tcfg, out, seed=0, leaves=16000):
    """Trunk with bark and roots, branches, leaves. Trunk radius and size of the crown of the config, the rest is assumed."""
    rng = np.random.default_rng(seed)
    x, y = position
    r0, high, crown = tcfg['trunk_radius'], tcfg['trunk_height'], tcfg['canopy_radius']
    foot = np.array([x, y, float(ground.height(x, y)) - 0.05])
    steps = np.linspace(0, 1, 60)
    phases = rng.uniform(0, 2 * np.pi, 4)

    def bark(angle, step):
        z = step / 59 * high
        roots = 0.35 * np.exp(-z / 0.09) * (1 + 0.5 * np.cos(4 * angle + phases[0]))
        return 1 + roots + 0.05 * np.sin(3 * angle + 2.5 * z + phases[1]) + 0.03 * np.sin(11 * angle + 5 * z + phases[2])

    line = foot + np.stack([0.03 * np.sin(2.2 * steps + phases[3]) - 0.03 * np.sin(phases[3]), 0.02 * np.sin(3 * steps), (high + 0.05) * steps], -1)
    pieces = [_tube(line, r0 * np.linspace(1.0, 0.85, 60), 48, bark)]
    middle, ends = np.array([x, y, high + 0.6 * crown]), []
    for k in range(11):
        turn = 2 * np.pi * k / 11 + rng.uniform(-0.2, 0.2)
        rise = rng.uniform(-0.2, 1.2)
        end = middle + 0.85 * crown * np.array([np.cos(turn) * np.cos(rise), np.sin(turn) * np.cos(rise), np.sin(rise)])
        start = line[-1 - int(rng.integers(0, 12))]
        s = np.linspace(0, 1, 14)[:, None]
        bend = start + (end - start) * s + np.sin(np.pi * s) * rng.normal(0, 0.08, 3) + np.sin(np.pi * s) * [0, 0, 0.1]
        pieces.append(_tube(bend, np.linspace(0.045, 0.008, 14), 10))
        ends.append(bend[4:])
    vertices, uv, faces = _join(pieces)
    wood = Part(f'trunk_{seed}', '', vertices, vertex_normals(vertices, faces), uv, faces, Material(
        'bark', (0.35, 0.27, 0.2), *(str(next((DOWNLOADS / f'bark_{k}').glob('*.jpg'))) for k in ('color', 'normal', 'rough'))))
    # Leaves: folded diamonds of 7 x 4 cm, thicker towards the outside of the crown
    ways = rng.normal(0, 1, (leaves, 3))
    ways /= np.linalg.norm(ways, axis=1, keepdims=True)
    centers = middle + ways * crown * (rng.random(leaves) ** 0.45 * rng.uniform(0.8, 1.03, leaves))[:, None]
    along = rng.normal(0, 1, (leaves, 3)) + [0, 0, -0.5]
    along /= np.linalg.norm(along, axis=1, keepdims=True)
    across = np.cross(along, rng.normal(0, 1, (leaves, 3)) + [0, 0, 2.0])
    across /= np.linalg.norm(across, axis=1, keepdims=True)
    fold = np.cross(across, along)
    size = rng.uniform(0.7, 1.2, (leaves, 1))
    corners = np.stack([centers - 0.035 * size * along, centers + 0.02 * size * across + 0.006 * fold, centers + 0.035 * size * along,
                        centers - 0.02 * size * across + 0.006 * fold], 1).reshape(-1, 3)
    faces = (np.array([[0, 1, 2], [0, 2, 3]])[None] + 4 * np.arange(leaves)[:, None, None]).reshape(-1, 3)
    shades = np.array([0.16, 0.34, 0.09]) * rng.uniform(0.6, 1.5, (64, 1)) * rng.uniform(0.85, 1.15, (64, 3))
    file = out / 'leaves.png'
    cv2.imwrite(str(file), (255 * np.clip(shades[None, :, ::-1], 0, 1)).astype(np.uint8).repeat(4, 0))
    uv = np.stack([np.repeat((rng.integers(0, 64, leaves) + 0.5) / 64, 4), np.full(4 * leaves, 0.5)], -1)
    leaf = Part(f'leaves_{seed}', '', corners, vertex_normals(corners, faces), uv, faces, Material('leaves', picture=str(file), roughness=0.5))
    return [wood, leaf]


def apple_parts(config, apples, out):
    parts = []
    for apple in apples:
        file = out / f'{apple.name}.png'
        cv2.imwrite(str(file), paint(apple.shape, config['apples']['skins'][apple.shape.skin]))
        parts.append(Part(apple.name, apple.name, *apple_mesh(apple.shape), Material(apple.name, picture=str(file), roughness=0.35)))
    return parts


def robot_parts(robot):
    parts = []
    for k, visual in enumerate(robot.visuals):
        if visual.kind == 'box':
            mesh = trimesh.creation.box(visual.size)
        elif visual.kind == 'cylinder':
            mesh = trimesh.creation.cylinder(visual.size[0], visual.size[1], sections=64)
        elif visual.kind == 'sphere':
            mesh = trimesh.creation.icosphere(4, visual.size[0])
        else:
            mesh = trimesh.load(visual.size[0], force='mesh')
        corners = np.asarray(mesh.vertices)[mesh.faces]
        # Smooth over gentle edges, sharp over the others: normal of a corner = mean of the faces around it that turn by less than 30 degrees
        flat = np.asarray(mesh.face_normals)
        around = mesh.vertex_faces[mesh.faces]                                  # (faces, 3, most)
        near = np.where(around[..., None] >= 0, flat[around], 0)
        close = (near * flat[:, None, None]).sum(-1, keepdims=True) > 0.87
        normals = (near * close * np.asarray(mesh.area_faces)[around][..., None]).sum(2)
        normals /= np.maximum(np.linalg.norm(normals, axis=-1, keepdims=True), 1e-12)
        color = tuple(round(c, 3) for c in visual.color)
        name = 'robot_' + '_'.join(str(round(255 * c)) for c in color)
        parts.append(Part(f'robot_{k}', visual.body, corners.reshape(-1, 3), normals.reshape(-1, 3), np.zeros((len(flat) * 3, 2)),
                          np.arange(len(flat) * 3).reshape(-1, 3), Material(name, color, roughness=0.5), visual.offset))
    return parts


def soil_material():
    return Material('soil', (0.3, 0.22, 0.15), *(str(next((DOWNLOADS / f'soil_{k}').glob('*.jpg'))) for k in ('color', 'normal', 'rough')))


def far_part(center, half, out, size=60.0):
    """Meadow around the field (one half side, or two), without blades: a plain with a picture of grass, 2 cm lower."""
    rng = np.random.default_rng(5)
    noise = sum(cv2.resize(rng.random((n, n)).astype(np.float32), (1024, 1024), interpolation=cv2.INTER_CUBIC) * w
                for n, w in ((1024, 0.5), (256, 0.3), (32, 0.2)))
    picture = np.array([0.15, 0.30, 0.08]) * (0.4 + 1.2 * noise[..., None])
    file = out / 'far.png'
    cv2.imwrite(str(file), (255 * np.clip(picture[..., ::-1], 0, 1)).astype(np.uint8))
    x, y = center
    outer, inner = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * size, np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (np.broadcast_to(half, 2) - 0.05)
    points = np.concatenate([outer, inner]) + [x, y]
    vertices = np.column_stack([points, np.full(8, -0.02)])
    faces = np.array([f for k in range(4) for f in ((k, (k + 1) % 4, 4 + (k + 1) % 4), (k, 4 + (k + 1) % 4, 4 + k))])
    return Part('far', '', vertices, np.tile([0, 0, 1.0], (8, 1)), vertices[:, :2] / 1.5, faces, Material('far', picture=str(file), roughness=0.9))
