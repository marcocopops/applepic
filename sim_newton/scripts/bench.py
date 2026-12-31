#!/usr/bin/env python3
"""T3a: images of one scene, memory, time per image, physics speed. One renderer per process.

.venv/bin/python scripts/bench.py pathtracing|minimal|warp [--seconds 10] [--out folder]
The robot drives slowly past the tree for `--seconds` of simulated time; both cameras of the robot give 5 images/s.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from one_tree import OUT, scene, START  # noqa: E402
from applepic_newton.orchard import look_at, robot_cameras  # noqa: E402
from applepic_newton.physics import World  # noqa: E402
from applepic_newton.scene import (Ground, apple_parts, far_part, grass_part, ground_part, robot_parts, soil_material, tree_parts)  # noqa: E402
from applepic_newton.urdf import Robot, expand  # noqa: E402


class Memory(threading.Thread):
    """Largest amount of video memory in use [MiB], all programs together."""

    def __init__(self):
        super().__init__(daemon=True)
        self.first, self.peak, self.running = self.read(), 0, True
        self.start()

    @staticmethod
    def read():
        return int(subprocess.run(['nvidia-smi', '--query-gpu=memory.used', '--format=csv,noheader,nounits'], capture_output=True, text=True).stdout)

    def run(self):
        while self.running:
            self.peak = max(self.peak, self.read())
            time.sleep(0.2)


def cameras(robot):
    return {
        **robot_cameras(robot),
        'photo': dict(body='', offset=look_at((1.9, 2.3, 0.95), (3.2, 4.0, 0.25)), width=1280, height=720, hfov=1.1, near=0.05),
        'close': dict(body='', offset=look_at((3.0, 3.35, 0.30), (3.35, 3.72, 0.03)), width=1280, height=720, hfov=0.75, near=0.02),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('renderer', choices=('pathtracing', 'minimal', 'warp'))
    parser.add_argument('--seconds', type=float, default=10.0)
    parser.add_argument('--out', type=Path, default=OUT / 'bench')
    parser.add_argument('--sky', type=float, default=3000.0)
    parser.add_argument('--half', type=float, default=2.0, help='half side of the square of grass [m]; 4.9 has as much grass as six trees')
    parser.add_argument('--still', action='store_true', help='only the four pictures')
    parser.add_argument('--set', action='append', default=[], help='render setting: name=Type:value')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    memory = Memory()
    config, apples = scene()
    robot = Robot.read(expand(OUT / 'applepic.urdf'))
    ground, center = Ground(1), config['trees'][0]
    begin = time.perf_counter()
    parts = [ground_part(ground, center, args.half, soil_material()), far_part(center, args.half, OUT),
             grass_part(ground, center, args.half, config, apples, OUT), *tree_parts(ground, center, config['tree'], OUT),
             *apple_parts(config, apples, OUT), *robot_parts(robot)]
    world = World(robot, config, apples, ground, START)
    views = cameras(robot)
    bodies = sorted({p.body for p in parts} | {c['body'] for c in views.values()} - {''} )
    bodies = [b for b in bodies if b]
    triangles = {k: sum(len(p.faces) for p in parts if p.name.startswith(k)) for k in ('grass', 'leaves', 'trunk', 'apple', 'robot', '')}
    if args.renderer == 'warp':
        from applepic_newton.warp_camera import Images
        images = Images(parts, views, bodies)
    else:
        from applepic_newton.ovrtx_camera import MODES, Images
        from applepic_newton.usd import write_scene
        settings = dict(MODES[args.renderer])
        for text in args.set:
            name, value = text.split('=', 1)
            kind, value = value.split(':', 1)
            settings[name] = (kind, {'Int': int, 'Float': float, 'Bool': lambda v: v == 'true'}.get(kind, str)(value))
        usd = OUT / f'scene_{args.renderer}.usdc'
        usd.unlink(missing_ok=True)
        write_scene(usd, parts, views, settings, sky=args.sky)
        images = Images(usd, bodies)
    world.step(240)                                     # the robot and the apples settle
    images.place(world.poses())
    print(f'scene ready in {time.perf_counter() - begin:.1f} s, triangles {triangles}', flush=True)
    begin = time.perf_counter()
    for _ in range(1 if args.renderer == 'warp' else 30):       # moving average of the path tracer
        shots = images.render(list(views), 1 / 30)
    print(f'first pictures in {time.perf_counter() - begin:.1f} s', flush=True)
    for name, shot in shots.items():
        cv2.imwrite(str(args.out / f'{args.renderer}_{name}.png'), shot[..., ::-1])
    result = {'renderer': args.renderer, 'memory_before': memory.first, 'triangles': triangles, 'settings': args.set}
    if not args.still:
        spent = {'physics': 0.0, 'images': []}
        images.render(['head', 'wrist'], 0.2)
        world.drive(0.10, 0.0)
        whole = time.perf_counter()
        ticks = round(args.seconds * 5)
        for tick in range(ticks):
            begin = time.perf_counter()
            world.step(round(0.2 / world.dt))
            spent['physics'] += time.perf_counter() - begin
            images.place(world.poses())
            begin = time.perf_counter()
            shot = images.render(['head', 'wrist'], 0.2)['head']
            if tick:                                    # the first one pays for the change of cameras, see Images.render
                spent['images'].append(time.perf_counter() - begin)
            if tick == ticks - 1:
                cv2.imwrite(str(args.out / f'{args.renderer}_moving.png'), shot[..., ::-1])
        whole = time.perf_counter() - whole
        result.update(simulated=args.seconds, real_time=args.seconds / whole, physics_real_time=args.seconds / spent['physics'],
                      images_ms=float(np.median(spent['images']) * 1e3), images_ms_max=float(max(spent['images']) * 1e3))
    memory.running = False
    result['memory_peak'] = memory.peak
    print(json.dumps(result, indent=1))
    (args.out / f'{args.renderer}.json').write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()
