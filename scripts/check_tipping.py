#!/usr/bin/env python3
"""Find the slope that tips the robot forward: arm folded, crate full of apples rolled to the front, wheels that cannot slip. Gazebo alone, no ROS node.

The normal wheels slide down before the robot tips; real tyres in dirt may hold better, so this is the safety limit.
Prints the angle computed from the masses of the URDF, then lets the robot stand on two slopes, 2.5 degrees less and more.
PASS when it holds on the first and tips on the second. Run it again whenever a mass or a position changes in the URDF.

Usage: scripts/check_tipping.py [--slopes 36 40] [--film FOLDER]   (after `make build`, ROS sourced)
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import xacro

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from check_base import MASS, RADIUS, write_world          # noqa: E402

URDF = os.path.join(HERE, '..', 'src/applepic_description/urdf/applepic.urdf.xacro')


def numbers(element, name):
    return [float(v) for v in element.get(name, '0 0 0').split()]


def frozen_robot():
    """SDF of the robot in one piece but for its wheels, with ten apples fixed in the crate."""
    robot = ET.fromstring(xacro.process_file(URDF).toxml())
    folded = {j.get('name'): float(j.find("state_interface[@name='position']/param[@name='initial_value']").text)
              for j in robot.findall('ros2_control/joint')}
    for joint in robot.findall('joint'):
        if joint.get('type') == 'revolute':
            joint.set('type', 'fixed')
            origin = joint.find('origin')
            turn = Rotation.from_euler('xyz', numbers(origin, 'rpy')) * Rotation.from_rotvec(
                folded[joint.get('name')] * np.array(numbers(joint.find('axis'), 'xyz')))
            origin.set('rpy', ' '.join(map(str, turn.as_euler('xyz'))))
            for tag in ('axis', 'limit', 'dynamics'):
                for element in joint.findall(tag):
                    joint.remove(element)
    with open(os.path.join(HERE, '..', 'learning/applepic_learning/crate_apples.json')) as f:
        pile = json.load(f)[0]
    for k, (x, y, z, _) in enumerate(pile):
        place = f'{x} {y} {z}'
        robot.append(ET.fromstring(
            f'<link name="load_{k}"><visual><geometry><sphere radius="{RADIUS}"/></geometry><material name="apple_red">'
            f'<color rgba="0.8 0.1 0.1 1"/></material></visual><inertial><mass value="{MASS}"/>'
            '<inertia ixx="2e-4" iyy="2e-4" izz="2e-4" ixy="0" ixz="0" iyz="0"/></inertial></link>'))
        robot.append(ET.fromstring(f'<joint name="load_{k}_joint" type="fixed"><parent link="base_footprint"/>'
                                   f'<child link="load_{k}"/><origin xyz="{place}"/></joint>'))
    for element in robot.findall('ros2_control'):
        robot.remove(element)
    for gazebo in robot.findall('gazebo'):
        for child in gazebo.findall('sensor') + [p for p in gazebo.findall('plugin') if 'ros2_control' in p.get('filename')]:
            gazebo.remove(child)
        if 'wheel' in gazebo.get('reference', ''):
            for tag in ('mu1', 'mu2'):
                gazebo.find(tag).text = '5.0'
    with tempfile.NamedTemporaryFile('w', suffix='.urdf') as f:
        f.write(ET.tostring(robot, encoding='unicode'))
        f.flush()
        sdf = subprocess.run(['gz', 'sdf', '-p', f.name], capture_output=True, text=True, check=True).stdout
    return sdf[sdf.index('<model'):sdf.rindex('</sdf>')]


def tipping_angle(model):
    total, moment = 0.0, np.zeros(3)
    for link in ET.fromstring(model).findall('link'):
        mass = float(link.findtext('inertial/mass'))
        place = np.array([float(v) for v in link.findtext('inertial/pose', '0 0 0').split()[:3]])
        if 'wheel' in link.get('name'):
            place = np.array([0.0, 0.0, 0.125])
        total, moment = total + mass, moment + mass * place
    x, _, z = moment / total
    return total, x, z, math.degrees(math.atan2(-x, z))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--slopes', type=float, nargs=2)
    parser.add_argument('--film', help='folder for scripts/prototype_film.py')
    args = parser.parse_args()
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, NodeOptions

    model = frozen_robot()
    mass, x, z, angle = tipping_angle(model)
    print(f'{mass:.1f} kg, centre of mass {-100 * x:.1f} cm behind the axle and {100 * z:.1f} cm high: tips at {angle:.1f} deg')
    share = subprocess.run(['ros2', 'pkg', 'prefix', '--share', 'applepic_description'], capture_output=True, text=True,
                           check=True).stdout.strip()
    folder = tempfile.mkdtemp(prefix='tipping_')
    runs = []
    for slope in args.slopes or (angle - 2.5, angle + 2.5):
        path = os.path.join(folder, f'{slope:.0f}.sdf')
        write_world(path, slope, 0.0)
        sdf = open(path).read().replace('<mu>1.0</mu><mu2>1.0</mu2>', '<mu>5.0</mu><mu2>5.0</mu2>')
        with open(path, 'w') as f:
            f.write(sdf.replace('</world>', model + '</world>'))
        env = {**os.environ, 'GZ_PARTITION': f'tipping_{os.getpid()}_{slope:.0f}', 'GZ_SIM_RESOURCE_PATH': os.path.dirname(share)}
        command = ['gz', 'sim', '-s', '-r', path]
        if args.film:
            subprocess.run([sys.executable, f'{HERE}/prototype_film.py', 'world', path, path, '--slope', str(slope)], check=True)
            command.insert(3, '--headless-rendering')
        tilts = []

        def on_poses(msg, tilts=tilts):
            for p in msg.pose:
                if p.name == 'applepic':
                    tilts.append(math.degrees(math.acos(max(-1, min(1, 1 - 2 * (p.orientation.x**2 + p.orientation.y**2))))))

        options = NodeOptions()
        options.partition = env['GZ_PARTITION']
        node = Node(options)
        node.subscribe(Pose_V, '/world/orchard/pose/info', on_poses)
        processes = []
        if args.film:
            processes.append(subprocess.Popen([sys.executable, f'{HERE}/prototype_film.py', 'record', f'{args.film}/tip{slope:.0f}',
                                               '--seconds', '14'], env=env, start_new_session=True))
            time.sleep(1.5)
        processes.append(subprocess.Popen(command, env=env, start_new_session=True, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL))
        runs.append((slope, tilts, node, processes))
    time.sleep(16 if args.film else 10)
    for *_, processes in runs:
        for process in processes[::-1]:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
    results = []
    for slope, tilts, _, _ in runs:
        if not tilts:
            sys.exit('FAIL: no pose from Gazebo')
        results.append(max(tilts) > 20)
        print(f'{slope:.1f} deg: {"tips over" if results[-1] else "holds"}')
    passed = results == [False, True]
    print('PASS' if passed else 'FAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
