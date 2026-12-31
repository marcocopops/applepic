#!/usr/bin/env python3
"""Walk a camera around the simulated robot, and film the crate while it fills. Run by scripts/film_prototype_tests.sh.

Writes OUT/fill/<sim_ms>.jpg, OUT/turn/<k>.jpg, OUT/<view>.jpg for each of `VIEWS`, and OUT/head.jpg, OUT/wrist.jpg (cameras of
the robot).

Usage: scripts/film_robot_views.py OUT (starts its own simulation; ROS sourced)
"""
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check_crate import put_down, SPOTS          # noqa: E402
from prototype_film import camera          # noqa: E402

CENTRE = (-0.10, 0.0, 0.25)
VIEWS = {'front': ((2.1, 0.0, 0.30), CENTRE), 'side': ((-0.13, 2.1, 0.30), (-0.13, 0, 0.30)), 'top': ((-0.12, 0.001, 2.2), (-0.12, 0, 0.2)),
         'back': ((-1.6, -1.3, 1.1), CENTRE), 'crate': ((0.42, -0.62, 0.78), (-0.03, -0.02, 0.18)), 'robot': ((1.5, -1.4, 1.15), (0.0, 0.0, 0.27))}
FILL_VIEW = ((0.55, -0.75, 0.95), (-0.04, -0.01, 0.18))
SIZES = (0.09, 0.075, 0.09, 0.06, 0.09, 0.075, 0.09, 0.06, 0.075, 0.09)
STEPS = 60


def look(eye, target):
    d = np.subtract(target, eye)
    return (*eye, 0.0, math.atan2(-d[2], math.hypot(d[0], d[1])), math.atan2(d[1], d[0]))


def main():
    out = os.path.abspath(sys.argv[1])
    for name in ('fill', 'turn'):
        os.makedirs(f'{out}/{name}', exist_ok=True)
    from applepic_gazebo.orchard import _apple, Apple, build_world_sdf, load_config
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.image_pb2 import Image as ImageMsg
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node, NodeOptions
    from scipy.spatial.transform import Rotation

    config = load_config('src/applepic_gazebo/config/orchard.yaml')
    config['trees'] = [[6.0, 3.0], [7.0, -3.0], [-6.0, 4.0]]
    world = build_world_sdf(config, []).replace(
        '</world>', camera('view', look(*FILL_VIEW), (1280, 960), 0.62, 25) + '</world>', 1)
    with open(f'{out}/world.sdf', 'w') as f:
        f.write(world)
    env = {**os.environ, 'GZ_PARTITION': f'views_{os.getpid()}', 'ROS_DOMAIN_ID': '55'}
    launch = subprocess.Popen(['ros2', 'launch', 'applepic_bringup', 'sim.launch.py', 'headless:=true', f'world:={out}/world.sdf'],
                              env=env, start_new_session=True, stdout=open(f'{out}/sim.log', 'w'), stderr=subprocess.STDOUT)
    options = NodeOptions()
    options.partition = env['GZ_PARTITION']
    node, images = Node(options), {}

    def on_image(name):
        def keep(msg):
            images[name] = (msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec, (msg.width, msg.height), msg.data)
        return keep

    for name, topic in (('view', 'film/view'), ('head', 'camera/image_raw'), ('wrist', 'wrist_camera/image_raw')):
        node.subscribe(ImageMsg, topic, on_image(name))

    def wait(condition, seconds=60):
        end = time.monotonic() + seconds
        while not condition():
            time.sleep(0.005)
            if time.monotonic() > end:
                raise TimeoutError('no image from Gazebo')

    def picture(name):
        _, size, data = images[name]
        return Image.frombuffer('RGB', size, data)

    def spawn(name, x, y, z, size):
        apples = {**config['apples'], 'radius': size / 2, 'mass': 0.25 * (size / 0.09) ** 3}
        sdf = _apple(Apple(name, 0, x, y), apples).replace(f'{y} {size / 2} 0 0 0</pose>', f'{y} {z} 0 0 0</pose>')
        node.request('/world/orchard/create', EntityFactory(sdf=f'<sdf version="1.9">{sdf}</sdf>'), EntityFactory, Boolean, 2000)

    def move(eye, target):
        """Move the camera and wait for an image taken from there."""
        x, y, z, *rpy = look(eye, target)
        pose, turn = Pose(name='view_camera'), Rotation.from_euler('xyz', rpy).as_quat()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = turn
        node.request('/world/orchard/set_pose', pose, Pose, Boolean, 2000)
        start = images['view'][0]
        wait(lambda: images['view'][0] > start + 0.13)

    try:
        wait(lambda: len(images) == 3 and images['view'][0] > 4.0)
        saved = -1.0
        places = put_down(np.random.default_rng(4), SIZES, [s for s in SPOTS if s[1] < 0])
        first = images['view'][0]
        for k, (size, place) in enumerate(zip(SIZES, places)):
            spawn(f'apple_{k}', *place, size)
            while images['view'][0] < first + 0.9 * (k + 1) + (1.0 if k == len(SIZES) - 1 else 0.0):
                if images['view'][0] > saved + 0.075:
                    saved = images['view'][0]
                    picture('view').save(f'{out}/fill/{round(1000 * saved):08d}.jpg', quality=90)
                time.sleep(0.003)
        spawn('apple_front', 0.32, 0.05, 0.0375, 0.075)
        for name, view in VIEWS.items():
            move(*view)
            picture('view').save(f'{out}/{name}.jpg', quality=93)
        for name in ('head', 'wrist'):
            picture(name).save(f'{out}/{name}.jpg', quality=93)
        for k in range(STEPS):
            a = 2 * math.pi * k / STEPS - 0.7
            move((CENTRE[0] + 1.75 * math.cos(a), 1.75 * math.sin(a), 1.0), CENTRE)
            picture('view').save(f'{out}/turn/{k:03d}.jpg', quality=92)
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(8)
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(launch.pid, signal.SIGKILL)       # gz can outlive the launch
        except ProcessLookupError:
            pass
    print('views saved')


if __name__ == '__main__':
    main()
