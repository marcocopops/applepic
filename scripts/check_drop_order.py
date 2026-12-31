#!/usr/bin/env python3
"""Where should the arm let go of the 1st, 2nd... 10th apple, when it cannot see the crate? Gazebo alone, no ROS node, no GPU.

The floor of the crate is tilted, so an apple let go at the back rolls away and leaves its place free. Twelve crates are filled one
apple at a time at the places of `DROP_ORDER` (learning/applepic_learning/prototype.py), a little off, as the arm does. Before each apple,
the room between it and the apples already there is measured: the policy was trained with 3 cm (a finger) nearly every time.
PASS when at least 90 % of the first seven apples have that room and none falls out; the last three have less.

Usage: scripts/check_drop_order.py [--pitch 0] [--seed 0] [--learn]   (ROS sourced). --pitch: robot on a slope, + = downhill.
--learn: choose the best place for each apple instead of reading `DROP_ORDER`, and print the list.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

import numpy as np

from check_crate import APPLES, CRATES, place, ROOT, world_sdf

sys.path.insert(0, os.path.join(ROOT, 'learning'))
from applepic_learning import prototype  # noqa: E402

OFF, HIGHER = 0.015, 0.03       # m: how far from the wanted place the trained arm lets go


def room(spots, diameter, others):
    """Distance between an apple at each of the `spots` and its nearest neighbour."""
    free = np.full(len(spots), 0.3)
    for x, y, _, d in others:
        free = np.minimum(free, np.hypot(*(spots - (x, y)).T) - (d + diameter) / 2)
    return free


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pitch', type=float, default=0.0)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--learn', action='store_true')
    args = parser.parse_args()
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, NodeOptions

    rng = np.random.default_rng(args.seed)
    sdf, apples = world_sdf(args.pitch, rng)
    options = NodeOptions()
    options.partition = f'drop_{os.getpid()}'
    node, poses, clock = Node(options), {}, [0.0]

    def on_poses(msg):
        clock[0] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        poses.update({p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose if p.name.startswith('apple_')})

    node.subscribe(Pose_V, '/world/crates/pose/info', on_poses)
    path = f'/tmp/check_drop_{os.getpid()}.sdf'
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

    order, rooms = [], np.zeros((APPLES, CRATES))
    try:
        settle(0.1)
        for k in range(APPLES):
            crates = [[(poses[n][0] - place(i)[0], poses[n][1] - place(i)[1], poses[n][2], apples[n][0])
                       for n in (f'apple_{i}_{j}' for j in range(k))] for i in range(CRATES)]
            sizes = [apples[f'apple_{i}_{k}'][0] for i in range(CRATES)]
            if args.learn:
                free = np.array([room(prototype.DROP_SPOTS, d, c) for d, c in zip(sizes, crates)])
                # Most crates with the room of a finger, then the most room in the others.
                order.append(prototype.DROP_SPOTS[(np.minimum(free, prototype.ROOM + 0.01).mean(0) + 1e-3 * free.mean(0)).argmax()])
            else:
                order.append(np.array(prototype.DROP_ORDER[k]))
            for i in range(CRATES):
                name, d = f'apple_{i}_{k}', sizes[i]
                rooms[k, i] = room(order[k][None], d, crates[i])[0]
                x, y = order[k] + rng.uniform(-OFF, OFF, 2)
                z = prototype.floor_height(x) + prototype.DROP_GAP + rng.uniform(0, HIGHER) + d / 2
                before, after = apples[name][1].split('<pose>', 1)
                text = f'{before}<pose>{place(i)[0] + x} {place(i)[1] + y} {z} 0 0 0{after[after.index("</pose>"):]}'
                node.request('/world/crates/create', EntityFactory(sdf=text), EntityFactory, Boolean, 2000)
            settle(1.5)
        spilled = sum(p[2] < 0.15 for p in poses.values())
    finally:
        os.killpg(server.pid, signal.SIGINT)
        try:
            server.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
        os.remove(path)
    enough = rooms > prototype.ROOM
    for k in range(APPLES):
        print(f'apple {k + 1:2d} at ({order[k][0]:.2f}, {order[k][1]:.2f}): 3 cm of room in {enough[k].sum():2d}/{CRATES} crates, '
              f'less than 0 in {(rooms[k] < 0).sum()}, smallest {100 * rooms[k].min():.1f} cm')
    if args.learn:
        print('DROP_ORDER =', [tuple(map(float, spot)) for spot in order])
    passed = enough[:7].mean() >= 0.90 and spilled == 0
    print(f'{"PASS" if passed else "FAIL"}: 3 cm of room for {100 * enough[:7].mean():.0f} % of the first seven apples and '
          f'{100 * enough[7:].mean():.0f} % of the others, {spilled} fell out of the crate')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
