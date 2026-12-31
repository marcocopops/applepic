#!/usr/bin/env python3
"""Board of pictures: what the robot believes about its crate, drawn on what its wrist camera sees, and seen from above against the truth.

  scripts/crate_view_board.py sim_newton/out/crates_test results.json board.jpg 2_10 5_5 ...      # results: eval_crate_view.py --output; <crate>_<apples>
Green outline: within 1 cm of the true place; orange: further. From above: true apples filled, believed ones as outlines.
"""
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from eval_crate_view import camera, crate_view, JOINTS, K, NEAR  # noqa: E402
from applepic_skills.kinematics import Arm  # noqa: E402

GOOD, BAD, SIZE = (90, 255, 60), (0, 140, 255), (400, 300)


def label(image, text, at, color=(255, 255, 255), scale=0.5):
    for c, w in ((0, 0, 0), 4), (color, 1):
        cv2.putText(image, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, c, w, cv2.LINE_AA)


def main():
    folder, results, out, *wanted = sys.argv[1:]
    folder, results = Path(folder), json.loads(Path(results).read_text())
    urdf, scenes = (folder / 'applepic.urdf').read_text(), json.loads((folder / 'scenes.json').read_text())
    crate, tip, rows = crate_view.Crate(urdf), Arm(urdf, JOINTS, tip='wrist_camera_optical_frame'), []
    back = np.linalg.inv(crate.pose)
    for number, level in (map(int, w.split('_')) for w in wanted):
        r = next(r for r in results if (r['crate'], r['level']) == (number, level))
        found = np.array(r['found']).reshape(-1, 4)
        true = np.array([a['place'] for a in r['apples']]).reshape(-1, 3)
        good = [len(true) > 0 and np.linalg.norm(true - f[:3], axis=1).min() <= NEAR for f in found]
        spheres = np.column_stack([found[:, :3] @ back[:3, :3].T + back[:3, 3], found[:, 3] - crate_view.SKIN])
        row = []
        for s in (s for s in scenes if (s['crate'], s['level']) == (number, level)):
            picture = cv2.imread(str(folder / s['picture']))
            view = crate_view.View(crate, picture, camera(tip, np.array(s['joints']) - r['joints_off']), K)
            if len(spheres):
                points, _, _, seen = view.outline(spheres)
                for p, ok, there in zip(points, good, seen):
                    if there:
                        cv2.polylines(picture, [np.round(p * crate_view.SCALE).astype(int)], True, GOOD if ok else BAD, 4, cv2.LINE_AA)
            row.append(cv2.resize(picture, SIZE, interpolation=cv2.INTER_AREA))
        top = np.full((SIZE[1], SIZE[0], 3), 245, np.uint8)

        def pixel(x, y):
            return round(SIZE[0] / 2 - 620 * y), round(SIZE[1] / 2 - 620 * (x + 0.04))
        for p, h in crate.boxes:
            corners = [(crate.pose @ p @ [a * h[0], b * h[1], 0, 1])[:2] for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            cv2.fillPoly(top, [np.array([pixel(*c) for c in corners])], (150, 185, 215) if h[2] < 0.01 and min(h[:2]) > 0.02 else (90, 80, 70), cv2.LINE_AA)
        for a in r['apples']:
            cv2.circle(top, pixel(*a['place'][:2]), round(310 * a['diameter']), (70, 70, 215), -1, cv2.LINE_AA)
        for f, ok in zip(found, good):
            cv2.circle(top, pixel(*f[:2]), round(620 * f[3]), (0, 110, 0) if ok else BAD, 2, cv2.LINE_AA)
            label(top, f'{200 * f[3]:.1f}', (pixel(*f[:2])[0] - 12, pixel(*f[:2])[1] + 5), scale=0.4)
        label(row[0], f'{level} in the crate: {len(found)} found, {sum(good)} within 1 cm', (8, 22))
        rows.append(np.hstack([*row, top]))
    cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 90])


if __name__ == '__main__':
    main()
