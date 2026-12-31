"""R3: where the arm stops to look at the apple with its wrist camera before the policy picks it, and how it gets there.

    env -u PYTHONPATH CUDA_VISIBLE_DEVICES= .venv/bin/python scripts/r3_look_poses.py      # about 1 min, CPU

The policy sees the apple with the wrist camera for 0.3 s only before it closes the jaw. So the arm first stops above the zone. One
pose per quarter of the pick zone: the whole quarter must be in the picture, 3 cm around it too (error of the head camera), above
the fingers that hide its lower part. Among these poses, one near those the policy started from in training. The jaw arrives open. The straight
joint line from the folded pose must stay 1 cm away from the robot and from full crates. Writes `src/applepic_skills/config/look.json`.
"""

import json
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parents[1]))

import torch  # noqa: E402
import warp as wp  # noqa: E402

import crate_arm  # noqa: E402
import robot_layout  # noqa: E402
from applepic_learning import layout, prototype, reach, so101  # noqa: E402

ROOT = Path(__file__).parents[2]
OUTPUT = ROOT / 'src/applepic_skills/config/look.json'
FOCAL = 320 / np.tan(1.313 / 2)          # px, wrist camera of 640 x 480
FINGERS = 325                            # px, the fingers, open or closed, are below this line of the picture
ERROR = 0.03                             # m, error of the position given by the head camera
JAW = 1.2                                # rad, open: closed, a finger reached the apple before the jaw had opened, and pushed it
MARGIN = 0.01                            # m, between the arm and the rest
_S, _C = np.sin(0.9634), np.cos(0.9634)
_LINK = so101.rot_z(-np.pi / 2) @ np.array([[_C, 0, _S], [0, 1, 0], [-_S, 0, _C]]) @ np.diag([1.0, -1.0, -1.0])
OPTICAL = np.stack([-_LINK[:, 1], -_LINK[:, 2], _LINK[:, 0]], axis=1)     # right, down, forward, in the gripper frame


def room_in_picture(cell, q, places, radius):
    """Smallest distance [px] between the apples at `places` and the edge of the useful picture; negative: cut."""
    position, rotation = cell.arm.forward(q)
    origin = cell.world(position[:, 5] + rotation[:, 5] @ layout.WRIST_CAMERA)
    view = np.einsum('nji,nkj->nki', cell.turn @ rotation[:, 5] @ OPTICAL, places[None] - origin[:, None])
    depth = np.maximum(view[..., 2], 0.08)
    u, v, r = 320 + FOCAL * view[..., 0] / depth, 240 + FOCAL * view[..., 1] / depth, FOCAL * radius / depth
    room = np.minimum.reduce([u - r, 640 - u - r, v - r, FINGERS - v - r]).min(1)
    return np.where((view[..., 2] > 0.08).all(1), room, -1e9)


def quarter(job):
    """(place, room in the picture, distance to the poses of the training, pose) for one quarter of the zone."""
    i, j, starts = job
    cell = layout.Cell(robot_layout.STUDY, robot_layout.CHOSEN)
    rng = np.random.default_rng(10 * i + j)
    (x0, x1), (y0, y1) = prototype.PICK_ZONE
    half = np.array([(x1 - x0) / 4, (y1 - y0) / 4])
    centre = np.array([x0, y0]) + half * (2 * i + 1, 2 * j + 1)
    radius = 0.045
    places = np.array([[*(centre + (half + ERROR) * (a, b)), radius] for a in (-1, 0, 1) for b in (-1, 0, 1)])
    apples = [a for pile in prototype.PILES[:3] for a in pile]
    lower, upper = cell.arm.lower + 0.08, cell.arm.upper - 0.08
    collides = cell.collides
    cell.collides = lambda *a, **k: collides(*a, **{**k, 'margin': MARGIN})

    def score(q):
        near = np.array([np.abs(starts - x).max(1).min() for x in q[:, :5]])
        return 5 * np.minimum(room_in_picture(cell, q, places, radius), 5.0) - 20 * near

    best = []
    for _ in range(6):
        q = rng.uniform(lower, upper, (150_000, 6))
        q[:, 5] = JAW
        q = q[np.argsort(-room_in_picture(cell, q, places, radius))[:700]]
        best.append(q[~cell.collides(q, 0.09, apples, holding=False)])
    q = np.concatenate(best)
    value = score(q)
    for spread in (0.3, 0.2, 0.1, 0.05, 0.03):
        top = np.argsort(-value)[:60]
        q, value = q[top], value[top]
        more = np.clip((q[:, None] + rng.normal(0, spread, (len(q), 40, 6))).reshape(-1, 6), lower, upper)
        more[:, 5] = JAW
        more_value = score(more)
        keep = np.argsort(-more_value)[:600]
        more, more_value = more[keep], more_value[keep]
        clear = ~cell.collides(more, 0.09, apples, holding=False)
        q, value = np.concatenate([q, more[clear]]), np.concatenate([value, more_value[clear]])
    folded = prototype.FOLDED.copy()
    for k in np.argsort(-value)[:200:5]:
        if crate_arm.free(cell, folded, q[k], 0.09, apples, False):
            near = float(np.abs(starts - q[k, :5]).max(1).min())
            return centre, float(room_in_picture(cell, q[k:k + 1], places, radius)[0]), near, q[k]
    return centre, float(value.max()), None, None


def main():
    wp.config.quiet = True
    wp.set_device('cpu')
    robot_layout.start(reach.ReachStudy(so101.load_arm(), step_deg=3.0))
    resets = torch.load(ROOT / 'learning/logs/r2_resets.pt', weights_only=False)
    starts = resets['joints'][resets['phase'] == 1][::15, :5].numpy().astype(float)
    with Pool(4) as pool:
        found = pool.map(quarter, [(i, j, starts) for i in (0, 1) for j in (0, 1)], chunksize=1)
    looks = []
    for centre, room, near, pose in found:
        print(f'({centre[0]:.2f}, {centre[1]:.2f}): room {room:.0f} px, {near} rad from the training, '
              f'{None if pose is None else pose.round(2).tolist()}')
        if pose is not None:
            looks.append({'centre': centre.round(4).tolist(), 'pose': pose.round(4).tolist()})
    if len(looks) < 4:
        sys.exit('FAIL: a quarter of the zone has no pose')
    OUTPUT.parent.mkdir(exist_ok=True)
    OUTPUT.write_text(json.dumps({'looks': looks}, indent=1) + '\n')


if __name__ == '__main__':
    main()
