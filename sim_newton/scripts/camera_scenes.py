#!/usr/bin/env python3
"""What the cameras of the robot see in the realistic world, with the truth beside each picture. No ROS node; GPU.

  camera_scenes.py wrist --count 40    apples of the pick zone, arm at the pose where it looks at them
  camera_scenes.py head --count 40     robot around the trees of the orchard, facing them
Writes pictures and scenes.json (camera pose in the robot frame, apples in the robot frame) in OUT. Scored by scripts/eval_newton_cameras.py.
"""
import argparse
import fcntl
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton import ROOT  # noqa: E402
from applepic_newton.orchard import Orchard, robot_cameras  # noqa: E402
from applepic_newton.ovrtx_camera import Images, MODES  # noqa: E402
from applepic_newton.physics import World  # noqa: E402
from applepic_newton.urdf import expand, pose, Robot  # noqa: E402
from applepic_newton.usd import write_scene  # noqa: E402

FRAMES = 8          # pictures rendered after each jump: the path tracer averages over the last ones


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('camera', choices=('wrist', 'head'))
    parser.add_argument('--count', type=int, default=40)
    parser.add_argument('--config', default=str(ROOT / 'src/applepic_gazebo/config/orchard_real.yaml'))
    parser.add_argument('--seed', type=int, default=6)
    parser.add_argument('--trees', type=int, default=2)
    parser.add_argument('--out', type=Path, default=None)
    args = parser.parse_args()
    out = args.out or ROOT / f'sim_newton/out/scenes_{args.camera}'
    out.mkdir(parents=True, exist_ok=True)
    wrist = args.camera == 'wrist'
    orchard = Orchard(args.config, args.trees, args.count if wrist else 0, args.seed)
    robot = Robot.read(expand(out / 'applepic.urdf'))
    world = World(robot, orchard.config, orchard.apples, orchard.ground, (0.0, 0.0, 0.0) if wrist else (orchard.config['trees'][0][0] - 2.0, orchard.config['trees'][0][1], 0.0), orchard.field)
    views = robot_cameras(robot)
    parts = orchard.parts(robot, out)
    usd = out / 'scene.usdc'
    usd.unlink(missing_ok=True)
    write_scene(usd, parts, views, MODES['pathtracing'], sky=3000.0)
    with open('/tmp/applepic_ovrtx.lock', 'w') as lock:         # several OVRTX that start together block one another
        fcntl.flock(lock, fcntl.LOCK_EX)
        images = Images(usd, sorted(({p.body for p in parts} | {v['body'] for v in views.values()}) - {''}), log=str(out / 'ovrtx.log'))
        images.render(list(views), 1 / 30)
    rng, scenes = np.random.default_rng(args.seed), []
    if wrist:
        looks = json.loads((ROOT / 'src/applepic_skills/config/look.json').read_text())['looks']
        low, high = np.array(json.loads((ROOT / 'learning/policies/pick_crate.json').read_text())['pick_zone']).T
    waiting = {a.name: (a.x, a.y, 0.05) for a in orchard.apples}
    world.step(240)
    for k in range(args.count):
        if wrist:
            name = f'apple_{k}'
            spot = low + rng.random(2) * (high - low)
            place = world.poses()['base_footprint'] @ np.array([*spot, 0.0, 1.0])
            turn = rng.normal(size=4)
            world.place(name, (*place[:2], float(orchard.ground.height(*place[:2])) + 0.06), turn / np.linalg.norm(turn))
            world.move_arm(min(looks, key=lambda look: np.hypot(*np.subtract(look['centre'], spot)))['pose'])
            world.step(960 if k == 0 else 480)
        else:
            tree = np.array(orchard.config['trees'][k % len(orchard.config['trees'])], float)
            turn, away = rng.uniform(0, 2 * np.pi), rng.uniform(1.0, 2.4)
            x, y = tree + away * np.array([np.cos(turn), np.sin(turn)])
            yaw = turn + np.pi + rng.uniform(-0.6, 0.6)
            start = np.array([[np.cos(yaw / 2), np.sin(yaw / 2)]])[0]
            world.place('base', (x, y, float(orchard.ground.height(x, y)) + 0.03), (0.0, 0.0, start[1], start[0]))
            world.step(240)
        poses = world.poses()
        images.place(poses)
        for _ in range(FRAMES):
            shot = images.render(list(views), 1 / 30)[args.camera]
        cv2.imwrite(str(out / f'{k:03d}.png'), shot[..., ::-1])
        base = np.linalg.inv(poses['base_footprint'])
        view = views[args.camera]
        flat = pose(poses['base_footprint'][:3, 3], (0, 0, np.arctan2(poses['base_footprint'][1, 0], poses['base_footprint'][0, 0])))
        near = [a for a in orchard.apples if a.name == name] if wrist else orchard.apples
        scenes.append({
            'picture': f'{k:03d}.png', 'lean_deg': float(np.degrees(np.arccos(poses['base_footprint'][2, 2]))), 'joints': world.joints().tolist(),
            'camera': (base @ poses[view['body']] @ view['offset']).tolist(),
            'focal': view['width'] / 2 / np.tan(view['hfov'] / 2), 'size': [view['width'], view['height']],
            'trees': [(np.linalg.inv(flat) @ [*t, 0.0, 1.0])[:2].tolist() for t in orchard.config['trees']],
            'apples': [{'name': a.name, 'skin': a.shape.skin, 'diameter': a.shape.diameter, 'height': a.shape.height,
                        'place': (base @ poses[a.name])[:3, 3].tolist()} for a in near]})
        if wrist:
            world.place(name, waiting[name])
    (out / 'scenes.json').write_text(json.dumps(scenes))
    print(f'{len(scenes)} scenes in {out}')


if __name__ == '__main__':
    main()
