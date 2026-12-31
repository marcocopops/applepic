#!/usr/bin/env python3
"""Can the arm empty the crate, whatever the place where the apples roll? Gazebo alone, no ROS node, no GPU.

Twelve copies of the crate of the URDF get ten apples each (four with 9 cm apples, four with 6 cm, four mixed). They are put down
one by one and settle. Then again and again: the planner (learning/scripts/crate_arm.py) looks for an apple the arm can lift out, that apple is
removed, the others roll. A finger may push a loose apple 5 mm aside. PASS when at least 90 % of the apples come out and at most one jumps over the wall. Not simulated: the fingers pushing other apples.

Usage: scripts/check_crate.py [--pitch 0] [--save]   (ROS sourced). --pitch: robot on a slope, + = downhill.
--save writes the full crates to learning/applepic_learning/crate_apples.json, for the layout study.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import xacro

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(ROOT, 'src/applepic_description/urdf/applepic.urdf.xacro')
SIZES = [(0.09,), (0.06,), (0.06, 0.075, 0.09)]
CRATES, APPLES = 12, 10
# Where the arm lets go of the apples, one by one, robot frame: the back half of the crate, they roll forward by themselves.
SPOTS = [(-0.16, -0.17), (-0.16, -0.06), (-0.16, 0.05), (-0.16, 0.16), (-0.07, -0.17), (-0.07, -0.06), (-0.07, 0.05)]
RELEASE = 0.10             # m between the floor and the bottom of the apple: above the apples already there


def crate_sdf():
    """Collisions of the crate in the robot frame, as SDF."""
    robot = ET.fromstring(xacro.process_file(URDF).toxml())
    origin = robot.find("joint[@name='basket_joint']/origin")
    boxes = ''.join(
        f'<collision name="c{k}"><pose>{c.find("origin").get("xyz")} {c.find("origin").get("rpy", "0 0 0")}</pose><geometry><box><size>{c.find("geometry/box").get("size")}'
        '</size></box></geometry></collision>' for k, c in enumerate(robot.findall("link[@name='basket_link']/collision")))
    return f'<link name="crate"><pose>{origin.get("xyz")} {origin.get("rpy")}</pose>{boxes}</link>'


def floor_height(x):
    """Height of the crate's floor, robot frame."""
    return 0.16 + math.tan(math.radians(5)) * (0.15 - x)


def put_down(rng, diameters, spots=SPOTS):
    """Centre of each apple when the gripper opens, robot frame."""
    places = []
    for k, d in enumerate(diameters):
        if k % len(spots) == 0:
            order = rng.permutation(len(spots))
        x, y = spots[order[k % len(spots)]] + rng.uniform(-0.01, 0.01, 2)
        places.append((x, y, floor_height(x) + RELEASE + d / 2))
    return places


def place(i):
    return 1.0 * (i % 4), 1.0 * (i // 4)


def world_sdf(pitch, rng):
    crate, models, apples = crate_sdf(), '', {}
    pitch = math.radians(pitch)
    for i in range(CRATES):
        x, y = place(i)
        models += f'<model name="crate_{i}"><static>true</static><pose>{x} {y} 0 0 0 0</pose>{crate}</model>'
        sizes = rng.choice(SIZES[i % 3], APPLES)
        for k, (d, (a, b, c)) in enumerate(zip(sizes, put_down(rng, sizes))):
            mass = 0.25 * (d / 0.09) ** 3
            inertia = 0.4 * mass * (d / 2) ** 2
            apples[f'apple_{i}_{k}'] = float(d), (
                f'<sdf version="1.9"><model name="apple_{i}_{k}"><pose>{x + a} {y + b} {c} 0 0 0</pose><link name="link"><inertial>'
                f'<mass>{mass}</mass><inertia><ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz></inertia></inertial><collision '
                f'name="c"><geometry><sphere><radius>{d / 2}</radius></sphere></geometry></collision></link></model></sdf>')
    plugins = ''.join(f'<plugin filename="gz-sim-{a}-system" name="gz::sim::systems::{b}"/>' for a, b in (
        ('physics', 'Physics'), ('user-commands', 'UserCommands'), ('scene-broadcaster', 'SceneBroadcaster')))
    return (f'<sdf version="1.9"><world name="crates"><gravity>{9.81 * math.sin(pitch)} 0 {-9.81 * math.cos(pitch)}</gravity>'
            '<physics name="p" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>3</real_time_factor></physics>'
            f'{plugins}{models}</world></sdf>'), apples


class Planner:
    """learning/scripts/crate_arm.py in the Python environment of `learning/`."""

    def __init__(self):
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        env |= {'CUDA_VISIBLE_DEVICES': '', 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1'}
        self.process = subprocess.Popen(['.venv/bin/python', 'scripts/crate_arm.py'], cwd=os.path.join(ROOT, 'learning'), env=env,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def _read(self, key):
        for line in self.process.stdout:
            if line.startswith('{') and key in (reply := json.loads(line)):
                return reply[key]
        sys.exit('FAIL: the planner stopped (learning/scripts/crate_arm.py)')

    def wait(self):
        return self._read('ready')

    def ask(self, **request):
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        return self._read('answer')

    def close(self):
        self.process.stdin.close()
        self.process.wait(10)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pitch', type=float, default=0.0)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--save', action='store_true')
    parser.add_argument('--states', help='write every settled state to this file')
    args = parser.parse_args()
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, NodeOptions

    sdf, apples = world_sdf(args.pitch, np.random.default_rng(args.seed))
    planner = Planner()
    options = NodeOptions()
    options.partition = f'crate_{os.getpid()}'
    node, poses, clock = Node(options), {}, [0.0]

    def on_poses(msg):
        clock[0] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        poses.clear()
        poses.update({p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose if p.name.startswith('apple_')})

    node.subscribe(Pose_V, '/world/crates/pose/info', on_poses)
    path = f'/tmp/check_crate_{os.getpid()}.sdf'
    with open(path, 'w') as f:
        f.write(sdf)
    server = subprocess.Popen(['gz', 'sim', '-s', '-r', path], env={**os.environ, 'GZ_PARTITION': options.partition},
                              start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def settle(seconds):
        start, limit = clock[0], time.monotonic() + 30
        while clock[0] < start + seconds:
            time.sleep(0.02)
            if time.monotonic() > limit:
                sys.exit('FAIL: Gazebo does not run')

    left, states, stuck = [], [], set()
    try:
        planner.wait()
        settle(0.1)
        for k in range(APPLES):         # one apple at a time in each crate
            for i in range(CRATES):
                node.request('/world/crates/create', EntityFactory(sdf=apples[f'apple_{i}_{k}'][1]), EntityFactory, Boolean, 2000)
            settle(0.8)
        settle(1.5)
        spilled = [n for n, p in poses.items() if p[2] < 0.15]
        while True:
            now = dict(poses)
            crates = [{n: [now[n][0] - place(i)[0], now[n][1] - place(i)[1], now[n][2], apples[n][0]] for n in sorted(now)
                       if n.startswith(f'apple_{i}_') and n not in spilled} for i in range(CRATES)]
            states.append([list(c.values()) for c in crates])
            asked = [i for i in range(CRATES) if crates[i] and i not in stuck]
            if not asked:
                break
            removed = []
            answers = planner.ask(crates=[list(crates[i].values()) for i in asked])
            missed = [i for i, k in zip(asked, answers) if k is None]
            if missed:                  # the search is random: try harder before giving up
                again = planner.ask(crates=[list(crates[i].values()) for i in missed], seeds=8)
                answers = [k if k is not None else again[missed.index(i)] for i, k in zip(asked, answers)]
            for i, k in zip(asked, answers):
                if k is None:
                    stuck.add(i)
                else:
                    removed.append(list(crates[i])[k])
            for name in removed:
                node.request('/world/crates/remove', Entity(name=name, type=Entity.MODEL), Entity, Boolean, 2000)
            settle(1.2)
        left = [len(c) for c in crates]
    finally:
        os.killpg(server.pid, signal.SIGINT)
        planner.close()
        try:
            server.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
        os.remove(path)
    names = ('9 cm', '6 cm', 'mixed')
    for k, name in enumerate(names):
        print(f'{name:6s} apples left in the {len(left[k::3])} crates: {left[k::3]}')
    total = CRATES * APPLES - len(spilled)
    out = total - sum(left)
    print(f'{out}/{total} apples taken out, {len(spilled)} fell out of the crate while filling')
    if args.states:
        with open(args.states, 'w') as f:
            json.dump(states, f)
    if args.save:
        with open(os.path.join(ROOT, 'learning/applepic_learning/crate_apples.json'), 'w') as f:
            json.dump([np.round(c, 4).tolist() for c in states[0]], f)
            f.write('\n')
    passed = out >= 0.90 * total and len(spilled) <= 1
    print('PASS' if passed else 'FAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
