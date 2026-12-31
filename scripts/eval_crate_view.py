#!/usr/bin/env python3
"""Apples found in the pictures of the crate (sim_newton/scripts/crate_scenes.py) against the truth. No ROS node, no GPU.

  scripts/eval_crate_view.py sim_newton/out/crates_test [--joints 0.01]      # --joints: each joint stands that far [rad] from what its encoder says, as in T2
Visible: at least half of the apple is seen in one picture at least. PASS: 90 % of the visible apples found within 1 cm, and empty crates seen as empty.
"""
import argparse
import json
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/applepic_skills'), str(ROOT / 'src/applepic_perception')]
from applepic_skills import crate_view  # noqa: E402
from applepic_skills.kinematics import Arm, quat_matrix  # noqa: E402

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
FOCAL = 320 / np.tan(1.313 / 2)
K = (FOCAL, FOCAL, 320.0, 240.0)
NEAR = 0.01


def camera(arm, joints):
    out = np.eye(4)
    out[:3, 3], turn = arm.gripper(joints)
    out[:3, :3] = quat_matrix(turn)
    return out


def seen(crate, shots, apples):
    """Largest part of each true apple that one picture shows."""
    spheres = np.array([[*(np.linalg.inv(crate.pose) @ [*a['place'], 1])[:3], a['diameter'] / 2] for a in apples]).reshape(-1, 4)
    scene = crate_view.Scene(crate, shots)
    best = np.zeros(len(spheres))
    for view, row in zip(shots, scene.draw(spheres)):
        for k, one in enumerate(row):
            if one is None:
                continue
            free = one[2] & view.known[one[0], one[1]]
            cover = np.zeros(view.size[::-1], bool)
            for other in row:
                if other is not None and other[3] < one[3]:
                    cover[other[0], other[1]] |= other[2]
            free = free & ~cover[one[0], one[1]]
            whole = 0.5 * abs(np.sum(one[4][:, 0] * np.roll(one[4][:, 1], 1) - one[4][:, 1] * np.roll(one[4][:, 0], 1)))
            best[k] = max(best[k], free.sum() / whole)
    return best


def spoil(picture, amount, rng):
    """A worse camera: out of focus, another exposure, noise."""
    if not amount:
        return picture
    soft = cv2.GaussianBlur(picture, (0, 0), 1.2).astype(float) * np.exp(amount * rng.choice([-1, 1]))
    return np.clip(soft + rng.normal(0, 6, soft.shape), 0, 255).astype(np.uint8)


def judge(job):
    folder, scenes, joints, seed, correct, spoiled = job
    urdf = (folder / 'applepic.urdf').read_text()
    crate, tip = crate_view.Crate(urdf), Arm(urdf, JOINTS, tip='wrist_camera_optical_frame')
    rng = np.random.default_rng([seed, scenes[0]['crate']])
    bias = np.append(joints * rng.choice([-1, 1], 5), 0)
    hidden = cv2.imread(str(ROOT / 'src/applepic_skills/config/crate_finger.png'), 0) > 0
    shots, read = [spoil(cv2.imread(str(folder / s['picture'])), spoiled, rng) for s in scenes], [np.array(s['joints']) - bias for s in scenes]
    start = time.time()
    correction = crate_view.joint_errors(crate, shots, read, lambda q: camera(tip, q), K, hidden) if correct else np.zeros(6)
    pictures = [(p, camera(tip, q + correction)) for p, q in zip(shots, read)]
    found, gains = crate_view.find_apples(crate, pictures, K, hidden)
    seconds = time.time() - start
    truth = scenes[0]['apples']
    part = seen(crate, [crate_view.View(crate, p, np.array(s['camera']), K, hidden) for (p, _), s in zip(pictures, scenes)], truth) if truth else np.zeros(0)
    distance = np.linalg.norm(np.array([a['place'] for a in truth]).reshape(-1, 1, 3) - found[None, :, :3], axis=-1)
    rows, cols = linear_sum_assignment(np.minimum(distance, 0.05)) if distance.size else ([], [])
    pairs = {int(r): int(c) for r, c in zip(rows, cols) if distance[r, c] < 0.05}
    return {'crate': scenes[0]['crate'], 'level': scenes[0]['level'], 'seconds': seconds, 'joints_off': (bias - correction).tolist(), 'found': found.tolist(), 'gains': gains.tolist(),
            'apples': [{**a, 'seen': float(part[k]), 'off': float(distance[k, pairs[k]]) if k in pairs else None,
                        'by': (found[pairs[k], :3] - a['place']).tolist() if k in pairs else None,
                        'size_off': 2 * found[pairs[k], 3] - a['diameter'] if k in pairs else None} for k, a in enumerate(truth)],
            'ghosts': len(found) - sum(distance[r, c] < 0.03 for r, c in pairs.items())}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--joints', type=float, default=0.0)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--trust', action='store_true', help='the robot trusts its encoders: it does not correct them on the edges of the crate')
    parser.add_argument('--spoil', type=float, default=0.0, help='worse pictures: blur, noise, and an exposure wrong by this much (0.2: 20 %%)')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    groups = {}
    for s in json.loads((args.folder / 'scenes.json').read_text()):
        groups.setdefault((s['crate'], s['level']), []).append(s)
    with Pool(8, initializer=cv2.setNumThreads, initargs=(1,)) as pool:
        results = pool.map(judge, [(args.folder, g, args.joints, args.seed, not args.trust, args.spoil) for g in groups.values()], chunksize=1)
    ok = True
    for level in sorted({r['level'] for r in results}, reverse=True):
        rows = [r for r in results if r['level'] == level]
        apples = [a for r in rows for a in r['apples']]
        visible = [a for a in apples if a['seen'] >= 0.5]
        near = [a for a in visible if a['off'] is not None and a['off'] <= NEAR]
        off = [1000 * a['off'] for a in apples if a['off'] is not None]
        print(f"{level:2d} apples, {len(rows)} crates: {len(near)}/{len(visible)} visible within 1 cm; all: {sum(a['off'] is not None and a['off'] <= NEAR for a in apples)}/{len(apples)}, "
              f"within 2 cm {sum(a['off'] is not None and a['off'] <= 2 * NEAR for a in apples)}; ghosts {sum(r['ghosts'] for r in rows)}; "
              + (f"error median {np.median(off):.1f}, 90 % {np.percentile(off, 90):.1f} mm; size off {1000 * np.median([a['size_off'] for a in apples if a['off'] is not None]):+.1f} mm; " if off else '')
              + f"{np.mean([r['seconds'] for r in rows]):.1f} s")
    left = np.abs([r['joints_off'][:5] for r in results])
    print(f'joint errors left after the correction: {np.round(1000 * left.mean(0), 1).tolist()} mrad on average')
    apples = [a for r in results for a in r['apples'] if a['seen'] >= 0.5]
    share = np.mean([a['off'] is not None and a['off'] <= NEAR for a in apples])
    empty = [r for r in results if r['level'] == 0]
    ok = share >= 0.9 and not any(r['found'] for r in empty)
    if args.output:
        args.output.write_text(json.dumps(results, default=float))
    print(f"{'PASS' if ok else 'FAIL'}: {share:.1%} of {len(apples)} visible apples within 1 cm, {sum(not r['found'] for r in empty)}/{len(empty)} empty crates seen as empty")


if __name__ == '__main__':
    main()
