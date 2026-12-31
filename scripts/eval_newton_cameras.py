#!/usr/bin/env python3
"""Scores the detector on the pictures of sim_newton/scripts/camera_scenes.py (no ROS node, a few seconds).

  eval_newton_cameras.py wrist|head [--folder f] [--sat-min 100 ...] [--sheet sheet.jpg]
wrist: apples measured, error of the place and of the size. head: apples found among those the robot counts as visible, false ones, error.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src' / p) for p in ('applepic_perception', 'applepic_skills', 'applepic_mission')]
from applepic_mission.coverage import camera_footprint, point_in_convex  # noqa: E402
from applepic_perception import detector  # noqa: E402
from applepic_perception.projection import pixel_to_ray, project_pixel_to_plane, ray_hits_box, width_on_plane  # noqa: E402
from applepic_skills import wrist_view  # noqa: E402

CRATE = (-0.24, -0.25, 0.15), (0.15, 0.25, 0.26)        # of apple_detector


def wrist(scenes, folder, params):
    rows, drawn = [], []
    wrist_view.HsvParams = lambda **kw: detector.HsvParams(**{**params, **kw})
    for scene in scenes:
        picture = cv2.imread(str(folder / scene['picture']))
        camera, f, (w, h) = np.array(scene['camera']), scene['focal'], scene['size']
        apple = scene['apples'][0]
        found = wrist_view.nearest(wrist_view.apples_on_ground(picture, (f, f, w / 2, h / 2), camera[:3, 3], camera[:3, :3], 325), apple['place'][:2], 0.12)
        true = np.array(apple['place'])
        rows.append((apple['skin'], None if found is None else 1000 * float(np.linalg.norm(np.array(found[:3]) - true)),
                     None if found is None else 1000 * (2 * found[3] - apple['diameter'])))
        for (x, y, z, r), color in (((*true, apple['diameter'] / 2), (255, 255, 255)), *(() if found is None else ((found, (255, 255, 0)),))):
            p = camera[:3, :3].T @ (np.array([x, y, z]) - camera[:3, 3])
            cv2.circle(picture, (round(f * p[0] / p[2] + w / 2), round(f * p[1] / p[2] + h / 2)), round(f * r / p[2]), color, 2)
        mask = detector.red_mask(picture, detector.HsvParams(**{**params, 'close_kernel': 0}))
        picture[cv2.morphologyEx(mask, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)) > 0] = (0, 255, 0)
        cv2.putText(picture, f'{apple["skin"]} {rows[-1][1] and round(rows[-1][1])} {rows[-1][2] and round(rows[-1][2])} mm', (8, 30), 0, 0.9, (255, 255, 255), 2)
        drawn.append(picture)
    out = {'measured': sum(r[1] is not None for r in rows), 'count': len(rows)}
    for skin in sorted({r[0] for r in rows}):
        mine = [r for r in rows if r[0] == skin]
        ok = [r for r in mine if r[1] is not None]
        out[skin] = f'{len(ok)}/{len(mine)}, place {np.median([r[1] for r in ok] or [math.nan]):.1f} mm, size {np.median([r[2] for r in ok] or [math.nan]):.1f} mm'
    ok = [r for r in rows if r[1] is not None]
    if ok:
        out['place_mm'], out['size_mm'] = ([round(float(v), 1) for v in np.percentile([r[k] for r in ok], (50, 90))] for k in (1, 2))
    return out, drawn


def head(scenes, folder, params, min_width):
    visible = found_count = false = 0
    errors, drawn, missed, area = [], [], [], camera_footprint()
    for scene in scenes:
        picture = cv2.imread(str(folder / scene['picture']))
        camera, f, (w, h) = np.array(scene['camera']), scene['focal'], scene['size']
        k = [f, 0, w / 2, 0, f, h / 2, 0, 0, 1]
        spots = []
        detections = detector.detect_apples(picture, detector.HsvParams(**params))
        for d in detections:
            if ray_hits_box(camera[:3, :3] @ pixel_to_ray(d.u, d.v, k), camera[:3, 3], *CRATE):
                continue
            if width_on_plane(d.u, d.v, d.radius, k, camera[:3, :3], camera[:3, 3], 0.04) < min_width:
                continue
            spot = project_pixel_to_plane(d.u, d.v, k, camera[:3, :3], camera[:3, 3], plane_z=0.04, max_range=3.0)
            if spot:
                spots.append(spot)
        apples = [(a, np.array(a['place'][:2])) for a in scene['apples']]
        distances = np.array([[np.hypot(*(np.array(s) - p)) for _, p in apples] for s in spots]).reshape(len(spots), len(apples))
        false += int((distances.min(axis=1) > 0.3).sum()) if spots else 0
        for j, (apple, place) in enumerate(apples):
            start = camera[:2, 3]
            behind = any(np.linalg.norm(np.subtract(t, start)) < np.linalg.norm(place - start) and abs(np.cross(place - start, np.subtract(t, start))) / np.linalg.norm(place - start) < 0.15
                         for t in scene['trees'])
            if not point_in_convex(area, *place) or behind:
                continue
            visible += 1
            if spots and distances[:, j].min() < 0.3:
                found_count += 1
                errors.append(float(distances[:, j].min()))
            else:
                missed.append(apple['skin'])
            p = camera[:3, :3].T @ (np.array(apple['place']) - camera[:3, 3])
            cv2.circle(picture, (round(f * p[0] / p[2] + w / 2), round(f * p[1] / p[2] + h / 2)), 26, (255, 255, 255), 2)
        drawn.append(detector.annotate(picture, detections))
    return {'visible': visible, 'found': found_count, 'false': false, 'pictures': len(scenes), 'missed': {s: missed.count(s) for s in sorted(set(missed))},
            'error_m': [round(float(v), 3) for v in np.percentile(errors, (50, 90))] if errors else None}, drawn


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('camera', choices=('wrist', 'head'))
    parser.add_argument('--folder', type=Path)
    parser.add_argument('--sat-min', type=int, nargs='+', default=[detector.HsvParams().sat_min])
    parser.add_argument('--val-min', type=int, nargs='+', default=[detector.HsvParams().val_min])
    parser.add_argument('--min-width', type=float, nargs='+', default=[0.03], help='head: m, smallest spot kept, see apple_detector')
    parser.add_argument('--sheet', help='pictures with the outline seen (green), the measure (blue) and the truth (white)')
    args = parser.parse_args()
    folder = args.folder or ROOT / f'sim_newton/out/scenes_{args.camera}'
    scenes = json.loads((folder / 'scenes.json').read_text())
    for sat, val, width in itertools.product(args.sat_min, args.val_min, args.min_width if args.camera == 'head' else [None]):
        params = {'sat_min': sat, 'val_min': val}
        result, drawn = head(scenes, folder, params, width) if args.camera == 'head' else wrist(scenes, folder, params)
        print(json.dumps({**params, **({'min_width': width} if width is not None else {}), **result}))
    if args.sheet:
        small = [cv2.resize(p, (480, round(480 * p.shape[0] / p.shape[1]))) for p in drawn[:16]]
        small += [np.zeros_like(small[0])] * (-len(small) % 4)
        cv2.imwrite(args.sheet, np.vstack([np.hstack(small[i:i + 4]) for i in range(0, len(small), 4)]))


if __name__ == '__main__':
    main()
