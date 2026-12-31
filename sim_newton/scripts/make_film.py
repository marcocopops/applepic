#!/usr/bin/env python3
"""One H.264 film from the pictures of `check_unload.py --film` or of `ros_world.py --view` (scripts/check_depot.py --film): the outside view, with the wrist and head
cameras beside it. Or from the finished pictures `frame_*.jpg` of `film_mission.py`, one after the other.

    uv run --no-project --with imageio-ffmpeg --with imageio --with opencv-python-headless python scripts/make_film.py <folder> <film.mp4> [--speed 4 --board board.jpg --from 10 --to 60]

`--board`: twelve pictures of the film on one sheet, to check it.
"""
import argparse
from pathlib import Path

import cv2
import imageio.v2 as imageio
import numpy as np

SHOTS, ROS_SHOTS = 15, 10        # pictures per simulated second
FPS = 20


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('film', type=Path)
    parser.add_argument('--speed', type=float, default=4.0, help='times faster than the simulated time')
    parser.add_argument('--board', type=Path)
    parser.add_argument('--from', dest='start', type=float, default=0.0, help='simulated s from the first picture')
    parser.add_argument('--to', dest='end', type=float, help='simulated s from the first picture')
    parser.add_argument('--crf', type=int, default=26, help='of H.264: larger is lighter')
    args = parser.parse_args()
    ready = sorted(args.folder.glob('frame_*.jpg'))
    ros = (args.folder / 'film_wrist').is_dir()              # named by time x 120, all taken at the same moments
    folders = ('film', 'film_wrist', 'film_head') if ros else ('film', 'wrist', 'head')
    rate, names = ROS_SHOTS if ros else SHOTS, sorted(f.name for f in (args.folder / 'film').glob('*.jpg'))
    names = [f.name for f in ready] or [n for n in names if all((args.folder / f / n).exists() for f in folders)]

    def frame(i):
        if ready:
            return cv2.imread(str(ready[i]))
        views = [cv2.imread(str(args.folder / name / names[i])) for name in folders]
        out = np.hstack([cv2.resize(views[0], (960, 540)), np.vstack([cv2.resize(v, (360, 270)) for v in views[1:]])])
        cv2.putText(out, f'x{args.speed:g}', (12, 528), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        return out
    first, last = int(args.start * rate), min(len(names), int(args.end * rate) if args.end else len(names))
    steps = np.arange(len(ready)) if ready else np.arange(first, last, rate * args.speed / FPS).astype(int)
    with imageio.get_writer(args.film, fps=FPS, codec='libx264', macro_block_size=2,
                            output_params=['-crf', str(args.crf), '-pix_fmt', 'yuv420p', '-movflags', '+faststart']) as film:
        for i in steps:
            film.append_data(frame(i)[..., ::-1])
    if args.board:
        rows = np.linspace(steps[0], steps[-1], 12).astype(int).reshape(4, 3)
        cv2.imwrite(str(args.board), np.vstack([np.hstack([cv2.resize(frame(i), (660, 270)) for i in row]) for row in rows]))
    print(f'{args.film}: {len(steps) / FPS:.0f} s, {args.film.stat().st_size / 1e6:.1f} MB')


if __name__ == '__main__':
    main()
