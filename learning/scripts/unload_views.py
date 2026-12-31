"""Which apples of a full crate the wrist camera sees, and from where (night task T2, step 2). Geometry only: no picture, no detector.

    env -u PYTHONPATH CUDA_VISIBLE_DEVICES= .venv/bin/python scripts/unload_views.py      # under 1 min, CPU

The twelve full crates of crate_apples.json. Seen part of an apple: points of its disc that are in the picture, above the line of the fingers, and
hidden neither by another apple nor by a board. Few fixed poses are chosen, the same for all crates, that see the most apples at least half.
Each one keeps 1 cm from the robot and from every apple of the twelve crates, and is reached from the folded pose by a straight joint line.
"""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import warp as wp  # noqa: E402

import crate_arm  # noqa: E402
from r3_look_poses import FINGERS, FOCAL, JAW, OPTICAL  # noqa: E402
import robot_layout  # noqa: E402
from applepic_learning import layout, prototype, reach, so101  # noqa: E402

HALF = 0.5
ROOT = Path(__file__).parents[2]
_k = np.arange(40) + 0.5
DISC = np.sqrt(_k / 40)[:, None] * np.stack([np.cos(2.4 * _k), np.sin(2.4 * _k)], 1)       # points spread over a disc


def camera(cell, q):
    position, rotation = cell.arm.forward(q)
    return cell.world(position[:, 5] + rotation[:, 5] @ layout.WRIST_CAMERA), cell.turn @ rotation[:, 5] @ OPTICAL


def seen(cell, origins, turns, apples):
    """Seen part (poses, apples) of the disc of each apple."""
    centre, radius = apples[:, :3], apples[:, 3] / 2
    out = np.zeros((len(origins), len(apples)))
    for i, (origin, turn) in enumerate(zip(origins, turns)):
        ahead = centre - origin
        distance = np.linalg.norm(ahead, axis=1)
        ahead /= distance[:, None]
        side = np.cross(ahead, [0.3, 0.9, 0.3])
        side /= np.linalg.norm(side, axis=1)[:, None]
        up = np.cross(ahead, side)
        points = centre[:, None] + 0.97 * radius[:, None, None] * (DISC[None, :, :1] * side[:, None] + DISC[None, :, 1:] * up[:, None])
        view = (points - origin) @ turn
        depth = np.maximum(view[..., 2], 1e-3)
        u, v = 320 + FOCAL * view[..., 0] / depth, 240 + FOCAL * view[..., 1] / depth
        good = (view[..., 2] > 0.04) & (u > 0) & (u < 640) & (v > 0) & (v < FINGERS)
        way = points - origin
        length = np.linalg.norm(way, axis=-1)
        rays = way / length[..., None]
        for k in range(len(apples)):                      # another apple in front
            along = rays @ (centre[k] - origin)
            off = np.sqrt(np.maximum(((centre[k] - origin)**2).sum() - along**2, 0))
            hides = (off < radius[k]) & (along < distance[:, None] - 0.3 * radius[:, None]) & (along > 0)
            hides[k] = False
            good &= ~hides
        flat = points.reshape(-1, 3)
        frames = zip(cell._frames(np.concatenate([origin[None], flat])[None]))
        for (local, boxes), in frames:
            start, end = local[0, 0], local[0, 1:]
            step = np.where(np.abs(end - start) < 1e-9, 1e-9, end - start)
            for low, high in boxes:
                a, b = (np.asarray(low) - start) / step, (np.asarray(high) - start) / step
                enter, leave = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
                good &= ~((enter < leave) & (leave > 0) & (enter < 0.93)).reshape(good.shape)
        out[i] = good.mean(1)
    return out


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    robot_layout.start(reach.ReachStudy(so101.load_arm(), step_deg=3.0))
    cell = layout.Cell(robot_layout.STUDY, robot_layout.CHOSEN)
    crates = [np.array(c) for c in json.loads((ROOT / 'learning/applepic_learning/crate_apples.json').read_text())]
    everything = [np.array(a) for c in crates for a in c]
    rng, folded = np.random.default_rng(0), prototype.FOLDED.copy()

    def look(q):
        origins, turns = camera(cell, q)
        return np.concatenate([seen(cell, origins, turns, c) for c in crates], axis=1)

    print(f'folded: {np.mean(look(folded[None])[0] >= HALF):.0%} of the apples seen at least half')
    lower, upper = cell.arm.lower + 0.08, cell.arm.upper - 0.08
    marks = np.array([[x, y, 0.23] for x in (-0.15, -0.05, 0.05, 0.12) for y in (-0.2, -0.07, 0.07, 0.2)])
    q = rng.uniform(lower, upper, (200_000, 6))
    q[:, 5] = JAW
    origins, turns = camera(cell, q)
    view = np.einsum('nji,nkj->nki', turns, marks[None] - origins[:, None])
    depth = np.maximum(view[..., 2], 1e-3)
    u, v = 320 + FOCAL * view[..., 0] / depth, 240 + FOCAL * view[..., 1] / depth
    inside = ((view[..., 2] > 0.08) & (u > 0) & (u < 640) & (v > 0) & (v < FINGERS)).sum(1)
    q = q[np.argsort(-inside - 0.5 * rng.random(len(q)))[:6000]]
    q = q[~np.concatenate([cell.collides(part, 0.09, everything, holding=False, margin=0.01) for part in np.array_split(q, 12)])]
    parts = look(q[:900])
    print(f'{len(q)} poses without collision, {min(len(q), 900)} looked at')
    kept, best = [], np.zeros(parts.shape[1])
    for _ in range(4):
        gain = np.minimum(np.maximum(parts, best), HALF).sum(1)
        for k in np.argsort(-gain):
            if crate_arm.free(cell, folded, q[k], 0.09, everything, False):
                break
        kept.append(q[k].round(4).tolist())
        best = np.maximum(best, parts[k])
        per_size = {d: f'{np.mean(best[np.array([a[3] for a in everything]) == d] >= HALF):.0%}' for d in (0.06, 0.075, 0.09)}
        print(f'{len(kept)} pose(s): {np.mean(best >= HALF):.0%} seen at least half, {np.mean(best >= 0.25):.0%} a quarter, by size {per_size}; '
              f'worst crate {min(np.mean(best[i:i + 10] >= HALF) for i in range(0, 120, 10)):.0%}; {np.round(q[k], 2).tolist()}')
    print('from any pose:', f'{np.mean(parts.max(0) >= HALF):.0%}')
    print(json.dumps({'poses': kept}))


if __name__ == '__main__':
    main()
