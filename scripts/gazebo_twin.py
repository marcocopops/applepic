#!/usr/bin/env python3
"""The same place seen in both simulators, for the README: twin.jpg, Gazebo on the left, realistic world on the right.

Usage: scripts/gazebo_twin.py [--shots artifacts/readme/shots] [--world artifacts/full_mission/step4/seed42/orchard_red_seed42.sdf] [--time 15]
The right image is one of the shot `pick` of sim_newton/scripts/readme_shots.py. Gazebo then opens the same orchard, puts the robot at the same place and looks through the same camera.
Needs a built workspace with ROS sourced, and no other simulation in this ROS domain.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_media import fit, label, ROOT, Shot       # noqa: E402

SIZE = 1280, 720


def camera_sdf(eye, target, hfov):
    """A camera that does not move, at `eye`, aimed at `target` (gz cameras look along +X)."""
    dx, dy, dz = np.subtract(target, eye)
    pitch, yaw = math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx)
    return f"""
    <model name="twin_camera"><static>true</static><pose>{eye[0]} {eye[1]} {eye[2]} 0 {pitch} {yaw}</pose><link name="link">
      <sensor name="twin" type="camera"><topic>twin/image</topic><update_rate>2</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>{hfov}</horizontal_fov><image><width>{SIZE[0]}</width><height>{SIZE[1]}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>120</far></clip></camera></sensor></link></model>"""


def photograph(world, pose, out):
    """Starts Gazebo, waits for the arm to be folded, keeps the last picture."""
    from gz.msgs10.image_pb2 import Image as ImageMsg
    from gz.transport13 import Node
    shots = []

    def keep(msg):
        shots.append((msg.header.stamp.sec, bytes(msg.data)))
    node = Node()
    node.subscribe(ImageMsg, '/twin/image', keep)
    with open(out + '.log', 'w', encoding='utf-8') as log:
        launch = subprocess.Popen(['ros2', 'launch', 'applepic_bringup', 'sim.launch.py', 'headless:=true', f'world:={world}',
                                   *(f'{k}:={v:.4f}' for k, v in zip(('x', 'y', 'yaw'), pose))], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        limit = time.time() + 90
        while time.time() < limit and not (shots and shots[-1][0] >= 10):
            time.sleep(0.5)
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
    if not shots:
        sys.exit(f'no picture from Gazebo, see {out}.log')
    return Image.frombytes('RGB', SIZE, shots[-1][1])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--shots', default=os.path.join(ROOT, 'artifacts/readme/shots'))
    parser.add_argument('--world', default=os.path.join(ROOT, 'artifacts/full_mission/step4/seed42/orchard_red_seed42.sdf'))
    parser.add_argument('--time', type=float, default=15.0, help='simulated time of the picture, in the shot `pick`')
    parser.add_argument('--out', default=os.path.join(ROOT, 'docs/media/twin.jpg'))
    args = parser.parse_args()
    shot = Shot(os.path.join(args.shots, 'pick'))
    k = int(np.argmin([abs(r['t'] - args.time) for r in shot.rows]))
    base = np.array(shot.rows[k]['base'])
    with open(args.world, encoding='utf-8') as f:
        sdf = f.read()
    world = os.path.join(os.path.dirname(os.path.abspath(args.world)), 'twin.sdf')      # beside its meshes
    with open(world, 'w', encoding='utf-8') as f:
        f.write(sdf.replace('</world>', camera_sdf(shot.about['eye'], shot.about['target'], shot.about['lens']) + '\n  </world>', 1))
    gazebo = photograph(world, (base[0, 3], base[1, 3], math.atan2(base[1, 0], base[0, 0])), os.path.join(args.shots, 'twin'))
    gazebo.save(os.path.join(args.shots, 'twin_gazebo.jpg'), quality=95)
    sheet = Image.new('RGB', (1286, 400), 'white')
    for x, img, name in ((0, gazebo, 'Gazebo: quick tests'), (646, shot.image('film', k), 'Newton + OVRTX: realistic world')):
        sheet.paste(label(fit(img, (640, 400)), name), (x, 0))
    sheet.save(args.out, quality=86, optimize=True)
    print(args.out, os.path.getsize(args.out) // 1024, 'KB')


if __name__ == '__main__':
    main()
