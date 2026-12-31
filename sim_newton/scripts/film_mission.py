#!/usr/bin/env python3
"""Film a mission afterwards from the log of its poses (`ros_world.py --log`, written by scripts/e2e_mission.sh with UNLOAD=arm), with a camera that follows the robot.

    env -u PYTHONPATH .venv/bin/python scripts/film_mission.py <OUT of e2e_mission.sh> <folder of pictures> [--speed 12 --from 0 --to 300]      # GPU
    uv run --no-project --with imageio-ffmpeg --with imageio --with opencv-python-headless python scripts/make_film.py <folder of pictures> <film.mp4> --board board.jpg

Nothing is simulated again: the bodies are put where they were. One picture of the film every `speed` / 20 simulated seconds. Around a tree the camera stays on the outer side of
the robot, with the trunk behind it; at the depot it does not move. Views of the robot (wrist, head) beside it, and what the robot was doing (e2e_trajectory.csv).
A part of the mission: `--from`, `--to`; the pictures keep their number in the whole film, so two parts can be made at once, one folder each, then put together.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton.orchard import look_at, Orchard, robot_cameras  # noqa: E402
from applepic_newton.physics import matrices  # noqa: E402
from applepic_newton.urdf import expand, Robot  # noqa: E402

FPS, SKY = 20, 3000.0
DEPOT_VIEW = (-1.55, -1.75, 1.45), (0.35, 0.0, 0.05)        # eye and target from the depot
DEPOT_RANGE = 2.6                   # m, robot this close to the depot: the camera that does not move
AWAY, HEIGHT, AHEAD = 2.3, 1.55, 0.25                       # m, from the robot to the eye, height of the eye, height of the target
CLEAR = 1.7                         # m, between the eye and a trunk
SMOOTH = 2.5                        # s, of the movement of the camera
SUBFRAMES = 6                       # renderings per picture: the path tracer averages them
WORDS = {'INIT': 'start', 'GOTO_TREE': 'drives to a tree', 'SEARCH': 'looks for apples', 'PICK': 'picks an apple', 'GOTO_BASE': 'drives to the depot',
         'UNLOAD': 'empties the crate', 'DONE': 'done'}


def read(folder):
    """Times, names, poses (frames, bodies, 7), and what the log says of the run."""
    about = json.loads((folder / 'poses.json').read_text())
    width = 1 + 7 * len(about['names'])
    rows = np.fromfile(folder / 'poses.f32', np.float32)
    rows = rows[:len(rows) // width * width].reshape(-1, width)
    return rows[:, 0], about['names'], rows[:, 1:].reshape(len(rows), -1, 7), about


def camera_path(times, base, trees, depot):
    """Pose of the film camera at each time."""
    rate = 1 / np.median(np.diff(times))
    kernel = np.hanning(2 * int(SMOOTH * rate) + 1)[1:-1]
    kernel /= kernel.sum()

    def smooth(values):
        pad = len(kernel) // 2
        return np.stack([np.convolve(np.pad(v, pad, mode='edge'), kernel, 'valid') for v in values.T], 1)
    place = smooth(base[:, :2])
    gaps = place[:, None] - trees[None]
    far = np.linalg.norm(gaps, axis=2)
    # Away from the trunks, the near ones above all: continuous when the robot goes from one tree to the next
    out = (gaps / far[..., None] * np.exp(-far / 0.7)[..., None]).sum(1)
    out = smooth(out / np.linalg.norm(out, axis=1, keepdims=True))
    eye = place + AWAY * out / np.linalg.norm(out, axis=1, keepdims=True)
    for _ in range(3):
        for tree in trees:
            gap = eye - tree
            d = np.linalg.norm(gap, axis=1, keepdims=True)
            eye += gap / d * np.maximum(0.0, CLEAR - d)
    eye = smooth(eye)
    at_depot = np.linalg.norm(place - depot, axis=1) < DEPOT_RANGE
    return [look_at((*np.add(DEPOT_VIEW[0][:2], depot), DEPOT_VIEW[0][2]), (*np.add(DEPOT_VIEW[1][:2], depot), DEPOT_VIEW[1][2])) if near
            else look_at((*e, HEIGHT), (*p, AHEAD)) for e, p, near in zip(eye, place, at_depot)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--speed', type=float, default=12.0, help='times faster than the simulated time')
    parser.add_argument('--from', dest='start', type=float, default=0.0, help='simulated s')
    parser.add_argument('--to', dest='end', type=float, default=np.inf, help='simulated s')
    parser.add_argument('--every', type=int, default=1, help='only one picture of the film out of this many, to have a look')
    args = parser.parse_args()
    times, names, poses, about = read(args.run / 'world')
    with open(args.run / 'e2e_trajectory.csv', encoding='utf-8') as f:
        rows = [(float(r['t']), r['state']) for r in csv.DictReader(f)]
    clock, states = [r[0] for r in rows], [r[1] for r in rows]
    args.out.mkdir(parents=True, exist_ok=True)
    for old in args.out.glob('frame_*.jpg'):
        old.unlink()

    orchard = Orchard(about['config'], about['trees'], 0, about['seed'])
    robot = Robot.read(expand(args.out / 'applepic.urdf'))
    trees, depot = np.array(orchard.config['trees'], float), np.array(orchard.config['depot']['position'], float)
    base = poses[:, names.index('base_footprint')]
    path = camera_path(times, base, trees, depot)
    apples = [names.index(a.name) for a in orchard.apples]
    views = robot_cameras(robot)
    views['head'] |= dict(width=640, height=360)
    views['film'] = dict(body='film_rig', offset=np.eye(4), width=1280, height=720, hfov=0.95, near=0.05)

    from applepic_newton.ovrtx_camera import Images, MODES
    from applepic_newton.usd import write_scene
    parts = orchard.parts(robot, args.out)
    usd = args.out / 'scene.usdc'
    usd.unlink(missing_ok=True)
    write_scene(usd, parts, views, MODES['pathtracing'], sky=SKY)
    images = Images(usd, sorted(({p.body for p in parts} | {v['body'] for v in views.values()}) - {''}), log=str(args.out / 'ovrtx.log'))

    def show(i, count):
        images.place({**dict(zip(names, matrices(poses[i].astype(float)))), 'film_rig': path[i]})
        for _ in range(count):
            shots = images.render(list(views), 1 / 30)
        return shots
    wanted = np.arange(max(args.start, times[0]), min(args.end, times[-1]), args.speed / FPS * args.every)
    show(int(np.searchsorted(times, wanted[0])), 30)
    before = None
    for t in wanted:
        i = min(int(np.searchsorted(times, t)), len(times) - 1)
        cut = before is not None and np.linalg.norm(path[i][:3, 3] - path[before][:3, 3]) > 1.0
        shots = show(i, 20 if cut else SUBFRAMES)
        before = i
        robot_pose = matrices(base[i:i + 1].astype(float))[0]
        local = (poses[i, apples, :3] - robot_pose[:3, 3]) @ robot_pose[:3, :3]
        carried = int(((local[:, 0] > -0.24) & (local[:, 0] < 0.15) & (np.abs(local[:, 1]) < 0.25) & (local[:, 2] > 0.13) & (local[:, 2] < 0.32)).sum())
        laid = int(((np.abs(poses[i, apples, :2] - depot) < (0.75, 0.45)).all(1) & (poses[i, apples, 2] < 0.12)).sum())
        state = states[min(int(np.searchsorted(clock, t)), len(states) - 1)] if states else 'INIT'
        side = np.vstack([cv2.resize(shots['wrist'], (480, 360)), cv2.resize(shots['head'], (480, 270)), np.zeros((90, 480, 3), np.uint8)])
        frame = np.ascontiguousarray(np.hstack([shots['film'], side])[..., ::-1])
        for line, (text, size) in enumerate(((f'{WORDS.get(state, state)}', 0.8), (f'crate {carried}   at the depot {laid} of {len(apples)}   {int(t) // 60}:{int(t) % 60:02d}   x{args.speed:g}', 0.62))):
            cv2.putText(frame, text, (1292, 662 + 34 * line), cv2.FONT_HERSHEY_SIMPLEX, size, (255, 255, 255), 1 + (line == 0), cv2.LINE_AA)
        cv2.imwrite(str(args.out / f'frame_{round(t * FPS / args.speed):05d}.jpg'), frame, [cv2.IMWRITE_JPEG_QUALITY, 93])
    print(f'{len(wanted)} pictures')


if __name__ == '__main__':
    main()
