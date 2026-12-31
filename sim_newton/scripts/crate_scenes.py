#!/usr/bin/env python3
"""Pictures of the crate by the wrist camera from the poses where it looks into it, with the truth beside them. No ROS node; GPU.

  crate_scenes.py --set tuning     fillings of training_apples.json, one in three: to write and tune the detector
  crate_scenes.py --set test       the twelve crates of T2 (crate_apples.json), other apples: to judge it
Each crate is seen full, then with 5 apples, 2 and none, each time from the poses of `src/applepic_skills/config/crate_look.json`. The apples that were taken out lie on the
ground in front of the robot, where the camera sees some of them. The robot stands in another direction for each crate: other shadows.
Writes pictures and scenes.json (joint angles, true camera pose and true apples, robot frame) in OUT.
"""
import argparse
import copy
import fcntl
import json
from pathlib import Path
import random
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton import ROOT  # noqa: E402
from applepic_gazebo.apple_shape import draw_shape  # noqa: E402
from applepic_gazebo.orchard import Apple, load_config  # noqa: E402
from applepic_newton.orchard import robot_cameras  # noqa: E402
from applepic_newton.ovrtx_camera import Images, MODES  # noqa: E402
from applepic_newton.physics import JOINTS, World  # noqa: E402
from applepic_newton.scene import apple_parts, far_part, grass_part, Ground, ground_part, robot_parts, soil_material  # noqa: E402
from applepic_newton.urdf import expand, Robot  # noqa: E402
from applepic_newton.usd import write_scene  # noqa: E402

FRAMES = 8                      # pictures rendered after each jump: the path tracer averages over the last ones
POOL = 14                       # apples of each size class to draw from
CLASSES = {0.06: (0.060, 0.064), 0.075: (0.066, 0.075), 0.09: (0.080, 0.090)}      # m: never larger than the ball of the filling it replaces
LEVELS = (10, 5, 2, 0)          # apples in the crate
FIELD = ((0.0, 0.0), (2.5, 2.5))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--set', choices=('tuning', 'test'), required=True)
    parser.add_argument('--count', type=int, default=12)
    parser.add_argument('--config', default='orchard_red.yaml')
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args()
    out = args.out or ROOT / f'sim_newton/out/crates_{args.set}'
    out.mkdir(parents=True, exist_ok=True)
    seed = {'tuning': 100, 'test': 900}[args.set]
    name = {'tuning': 'training_apples', 'test': 'crate_apples'}[args.set]
    crates = json.loads((ROOT / f'learning/applepic_learning/{name}.json').read_text())
    if args.set == 'tuning':
        crates = [crates[3 * k + k % 3] for k in range(12)]          # one size, the other, mixed: as in the test
    looks = json.loads((ROOT / 'src/applepic_skills/config/crate_look.json').read_text())['poses']
    config = load_config(str(ROOT / 'src/applepic_gazebo/config' / args.config))
    config['trees'] = []
    draw, rng, pool = random.Random(seed), np.random.default_rng(seed), {}
    for size, span in CLASSES.items():
        fruit = copy.deepcopy(config['apples'])
        fruit['shape']['diameter'] = span
        pool[size] = [f'apple_{len(pool)}_{k}' for k in range(POOL)]
        pool[size] = {n: draw_shape(draw, fruit) for n in pool[size]}
    shapes = {n: s for group in pool.values() for n, s in group.items()}
    parking = {n: (-1.6 - 0.12 * (k // 14), 0.12 * (k % 14 - 6.5)) for k, n in enumerate(shapes)}
    apples = [Apple(n, 0, *parking[n], shape=s) for n, s in shapes.items()]
    ground = Ground(0, waves=())
    robot = Robot.read(expand(out / 'applepic.urdf'))
    world = World(robot, config, apples, ground, (0.0, 0.0, 0.0), FIELD)
    views = {'wrist': robot_cameras(robot)['wrist']}
    parts = [ground_part(ground, *FIELD, soil_material()), far_part(*FIELD, out), grass_part(ground, (0.0, 0.0), 1.2, config, [], out, hole=0.0),
             *apple_parts(config, apples, out), *robot_parts(robot)]
    usd = out / 'scene.usdc'
    usd.unlink(missing_ok=True)
    write_scene(usd, parts, views, MODES['pathtracing'], sky=3000.0)
    with open('/tmp/applepic_ovrtx.lock', 'w') as lock:         # several OVRTX that start together block one another
        fcntl.flock(lock, fcntl.LOCK_EX)
        images = Images(usd, sorted(({p.body for p in parts} | {'gripper_link', views['wrist']['body']}) - {''}), log=str(out / 'ovrtx.log'))
        images.render(['wrist'], 1 / 30)

    def put(name, spot, turn=None):
        """`spot` in the robot frame."""
        turn = rng.normal(size=4) if turn is None else turn
        world.place(name, (world.poses()['base_footprint'] @ [*spot, 1.0])[:3], turn / np.linalg.norm(turn))

    def set_arm(q):
        """The arm is there at once, then bends under its weight."""
        world.move_arm(q)
        now = world.state.joint_q.numpy()
        for joint, value in zip(JOINTS, q):
            now[world.coordinate[joint]] = value
        world.state.joint_q.assign(now)

    folded, scenes = world.joints(), []
    for number, crate in enumerate(crates[:args.count]):
        set_arm(folded)
        yaw = rng.uniform(-np.pi, np.pi)
        for n in shapes:
            world.place(n, (*parking[n], shapes[n].rest_height() + 0.002))
        world.place('base', (0.0, 0.0, 0.005), (0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)))
        world.step(240)
        inside, free = [], {s: list(rng.permutation(list(group))) for s, group in pool.items()}
        for x, y, z, size in crate:
            inside.append(str(free[size].pop()))
            put(inside[-1], (x, y, z + 0.002))
        ahead = [(x, y) for x in (0.45, 0.57) for y in (-0.25, -0.13, -0.01, 0.11, 0.23)]
        for level in LEVELS:
            while len(inside) > level:
                name = inside.pop(int(rng.integers(len(inside))))
                put(name, (*ahead.pop(int(rng.integers(len(ahead)))), shapes[name].diameter / 2 + 0.005))
            set_arm(folded)
            world.step(1200)
            for k, q in enumerate(looks):
                set_arm(q)
                world.step(200)
                poses = world.poses()
                images.place(poses)
                for _ in range(FRAMES):
                    shot = images.render(['wrist'], 1 / 30)['wrist']
                picture = f'{number:02d}_{level:02d}_{k}.png'
                cv2.imwrite(str(out / picture), shot[..., ::-1])
                base = np.linalg.inv(poses['base_footprint'])
                view = views['wrist']
                places = {n: (base @ poses[n])[:3, 3] for n in inside}
                scenes.append({'picture': picture, 'crate': number, 'level': level, 'look': k, 'joints': world.joints().tolist(),
                               'camera': (base @ poses[view['body']] @ view['offset']).tolist(), 'lean_deg': float(np.degrees(np.arccos(poses['base_footprint'][2, 2]))),
                               'apples': [{'name': n, 'skin': shapes[n].skin, 'diameter': shapes[n].diameter, 'height': shapes[n].height,
                                           'place': p.tolist()} for n, p in places.items()]})
        full = [s for s in scenes if s['crate'] == number and s['level'] == LEVELS[0]][-1]
        print(f'crate {number}: height of the apples {[round(a["place"][2], 3) for a in full["apples"]]}', flush=True)
    (out / 'scenes.json').write_text(json.dumps(scenes))
    print(f'{len(scenes)} pictures in {out}')


if __name__ == '__main__':
    main()
