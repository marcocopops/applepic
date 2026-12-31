#!/usr/bin/env python3
"""Pictures of the README, rendered from the log of the poses of one mission (`<OUT>/world/poses.f32`, see film_mission.py). Nothing is simulated again.

    env -u PYTHONPATH .venv/bin/python scripts/readme_shots.py <OUT of e2e_mission.sh> <folder> [--only pick empty --every 10]      # GPU
    ... <OUT> <folder> --stills 207 462 --view 0.9 1.0 1.9 4.1 4.0 0.1      # see.jpg and crate_view.jpg
Then `scripts/make_media.py --shots <folder>` and `scripts/gazebo_twin.py --shots <folder>`, from the root of the repository.

The times and the views are those of the mission of seed 42 of `orchard_red.yaml` (D50). The camera of a shot does not move: easier to follow, and lighter once compressed.
Writes `<folder>/<shot>/{film,head,wrist}_<number>.jpg` and `<folder>/<shot>/shot.json`: time, place of the robot and of its cameras, apples in the crate and at the depot for each picture.
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from film_mission import read  # noqa: E402  (puts applepic_newton on the path)
from applepic_newton.orchard import look_at, Orchard, robot_cameras  # noqa: E402
from applepic_newton.physics import matrices  # noqa: E402
from applepic_newton.urdf import expand, Robot  # noqa: E402

FPS = 12.5                          # of make_media.py
SKY = 3000.0
SUBFRAMES, SETTLE = 6, 24           # renderings per picture, averaged by the path tracer; more after a cut
LENS = 0.95                         # rad, horizontal field of view of the film camera
DEPOT = (-1.55, -1.60, 1.42), (0.27, 0.03, 0.05)
# Name: start, end [simulated s], speed, then eye and target [m, orchard]
SHOTS = {
    'leave': (1.0, 7.4, 2.5, (4.9, -0.5, 1.4), (2.15, 1.2, 0.2)),
    'pick': (9.0, 24.0, 2.5, (5.0, 1.9, 0.95), (3.85, 3.02, 0.22)),
    'tree1': (26.0, 187.0, 26.0, (0.9, 1.0, 1.9), (4.1, 4.0, 0.1)),
    'tree2': (203.0, 354.0, 30.0, (6.6, 0.3, 2.1), (10.1, 3.5, 0.0)),
    'tree3': (366.0, 410.0, 16.0, (12.6, 0.5, 1.9), (15.3, 3.2, 0.1)),
    'arrive': (433.0, 440.0, 3.0, *DEPOT),
    'empty': (474.0, 489.0, 2.5, *DEPOT),
    'rows': (489.0, 775.0, 32.0, *DEPOT),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--only', nargs='+', choices=SHOTS, help='some of the shots')
    parser.add_argument('--every', type=int, default=1, help='only one picture out of this many, to have a look')
    parser.add_argument('--stills', nargs='+', type=float, metavar='T', help='instead of the shots: the pictures of these simulated times, in <folder>/stills')
    parser.add_argument('--view', nargs=6, type=float, metavar='V', help='with --stills: eye x y z, target x y z')
    args = parser.parse_args()
    times, names, poses, about = read(args.run / 'world')
    orchard = Orchard(about['config'], about['trees'], 0, about['seed'])
    args.out.mkdir(parents=True, exist_ok=True)
    robot = Robot.read(expand(args.out / 'applepic.urdf'))
    depot, apples = np.array(orchard.config['depot']['position'], float), [names.index(a.name) for a in orchard.apples]
    cameras = robot_cameras(robot)
    views = {**cameras, 'film': dict(body='film_rig', offset=np.eye(4), width=1280, height=720, hfov=LENS, near=0.05)}

    if args.stills:
        shots = {'stills': (0.0, 0.0, 1.0, args.view[:3], args.view[3:])}
    else:
        shots = {name: SHOTS[name] for name in args.only or SHOTS}

    from applepic_newton.ovrtx_camera import Images, MODES
    from applepic_newton.usd import write_scene
    parts = orchard.parts(robot, args.out)
    bodies = sorted(({p.body for p in parts} | {v['body'] for v in views.values()}) - {''})
    usd = args.out / 'scene.usdc'
    usd.unlink(missing_ok=True)
    write_scene(usd, parts, views, MODES['pathtracing'], sky=SKY)
    images = Images(usd, bodies, log=str(args.out / 'ovrtx.log'))
    for name, (start, end, speed, eye, target) in shots.items():
        folder = args.out / name
        folder.mkdir(exist_ok=True)
        for old in folder.glob('*.jpg'):
            old.unlink()
        rig, rows = look_at(eye, target), []
        for k, t in enumerate(args.stills or np.arange(start, end, speed / FPS * args.every)):
            i = min(int(np.searchsorted(times, t)), len(times) - 1)
            places = dict(zip(names, matrices(poses[i].astype(float))))
            images.place({**places, 'film_rig': rig})
            for _ in range(SETTLE if args.stills or not k else SUBFRAMES):
                pictures = images.render(list(views), 1 / 30)
            for view, picture in pictures.items():
                cv2.imwrite(str(folder / f'{view}_{k:04d}.jpg'), picture[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
            base = places['base_footprint']
            local = (poses[i, apples, :3] - base[:3, 3]) @ base[:3, :3]
            crate = (local[:, 0] > -0.24) & (local[:, 0] < 0.15) & (np.abs(local[:, 1]) < 0.25) & (local[:, 2] > 0.13) & (local[:, 2] < 0.32)
            laid = (np.abs(poses[i, apples, :2] - depot) < (0.75, 0.45)).all(1) & (poses[i, apples, 2] < 0.12)
            rows.append(dict(t=float(times[i]), base=base.round(5).tolist(), crate=int(crate.sum()), laid=int(laid.sum()), apples=poses[i, apples, :3].round(4).tolist(),
                             **{view: (places[c['body']] @ c['offset']).round(6).tolist() for view, c in cameras.items()}))
        about_shot = dict(speed=speed, eye=eye, target=target, lens=LENS, pictures=rows)
        (folder / 'shot.json').write_text(json.dumps(about_shot))
        print(f'{name}: {len(rows)} pictures', flush=True)


if __name__ == '__main__':
    main()
