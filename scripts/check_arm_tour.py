#!/usr/bin/env python3
"""The arm picks an apple on the ground, puts it in the crate, then takes the crate's apples out onto two piles. Gazebo.

Run by scripts/check_arm_tour.sh, next to a simulation with `apple_holder`. The joint paths come from the planner of
learning/scripts/crate_arm.py, which gets the true places of the apples: this shows that the layout works, not that the robot
can do it alone (the policy is trained in R2). Writes OUT/tour.json: what happened when.
"""
import argparse
import json
import math
import sys
import time

import numpy as np

from check_crate import Planner

FOLDED = [-1.7959, -1.2933, -1.2654, -1.1502, 0.0942, 0.0]
JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
GROUND = [(0.32, 0.05), (0.34, 0.08)]                # apples to pick, robot frame
# Where the picked apples are let go: the back of the crate, about 4 cm above its floor, wherever there is room
DROP = [(x, y, z) for x in (-0.16, -0.13, -0.10, -0.07, -0.04) for y in (-0.10, -0.05, 0.0, 0.05, 0.10) for z in (0.25, 0.265, 0.28)]
PILES = [[(0.28, 0.31, 0.10)], [(0.32, -0.17, 0.10)]]     # good, bad
SPEED = 1.0                                          # rad/s, fastest joint


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', default='artifacts/arm_tour')
    parser.add_argument('--in-crate', type=int, default=8, help='apples in the crate at the start')
    parser.add_argument('--take-out', type=int, default=2)
    args = parser.parse_args()

    from applepic_gazebo.orchard import _apple, Apple, load_config
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    import rclpy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64MultiArray

    from check_crate import put_down, SPOTS

    planner = Planner()
    rclpy.init()
    node = rclpy.create_node('check_arm_tour')
    joints, held, clock, poses = {}, [False], [0.0], {}
    node.create_subscription(JointState, '/joint_states', lambda m: joints.update(zip(m.name, m.position)), 1)
    node.create_subscription(Bool, '/gripper/holding', lambda m: held.__setitem__(0, m.data), 1)
    commands = node.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)

    def on_poses(msg):
        clock[0] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        poses.update({p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose
                      if p.name.startswith('apple_') or p.name == 'applepic'})

    gz = GzNode()
    gz.subscribe(Pose_V, '/world/orchard/pose/info', on_poses)

    def wait(condition, seconds, what):
        end = time.monotonic() + seconds
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.01)
            if time.monotonic() > end:
                planner.close()
                sys.exit(f'FAIL: {what}')

    def rest(seconds):
        start = clock[0]
        wait(lambda: clock[0] > start + seconds, 40, 'the clock stopped')

    def send(q):
        commands.publish(Float64MultiArray(data=[float(v) for v in q]))

    def move(q, speed=SPEED):
        """Straight joint line, slow at both ends."""
        a, b, start = np.array([joints[n] for n in JOINTS]) if move.last is None else move.last, np.array(q), clock[0]
        seconds = max(0.2, 1.5 * np.abs(b - a).max() / speed)
        while (s := (clock[0] - start) / seconds) < 1:
            send(a + (3 * s**2 - 2 * s**3) * (b - a))
            rclpy.spin_once(node, timeout_sec=0.01)
        send(b)
        move.last = b
        moves.append((round(float(start), 2), round(clock[0], 2)))
        rest(0.05)
    move.last, moves = np.array(FOLDED), []

    def local(name):
        """Apple in the robot frame, which has not moved: it stands at the origin of the world."""
        return [a - b for a, b in zip(poses[name], poses['applepic'])]

    events = []

    def event(text):
        events.append((round(clock[0], 2), text))
        print(f'{clock[0]:6.1f} s  {text}', flush=True)

    sizes = {}

    def spawn(name, x, y, z, size):
        config = {**load_config('src/applepic_gazebo/config/orchard.yaml')['apples'], 'radius': size / 2, 'mass': 0.25 * (size / 0.09)**3}
        sdf = _apple(Apple(name, 0, x, y), config).replace(f'{y} {size / 2} 0 0 0</pose>', f'{y} {z} 0 0 0</pose>')
        gz.request('/world/orchard/create', EntityFactory(sdf=f'<sdf version="1.9">{sdf}</sdf>'), EntityFactory, Boolean, 2000)
        sizes[name] = size

    planner.wait()
    wait(lambda: 'applepic' in poses and set(JOINTS) <= set(joints) and commands.get_subscription_count() > 0, 60, 'no simulation')
    rng = np.random.default_rng(3)
    diameters = rng.choice([0.075, 0.09, 0.06], args.in_crate)
    for k, (x, y, z) in enumerate(put_down(rng, diameters, [s for s in SPOTS if s[1] < 0])):
        spawn(f'apple_{k}', x, y, z, float(diameters[k]))
        rest(0.7)
    rest(1.5)

    def in_crate():
        return [n for n in sizes if local(n)[0] < 0.15 and 0.15 < local(n)[2] < 0.36 and abs(local(n)[1]) < 0.25]

    def transfer(name, goal, texts):
        """Take one apple to `goal`; True when it was held all the way."""
        size = sizes[name]
        others = [[*local(n), sizes[n]] for n in sizes if n != name]
        plan = planner.ask(take=[*local(name), size], others=others, to=goal, start=move.last.tolist(), folded=FOLDED)
        if plan is None:
            return False
        event(texts[0])
        for q in plan['go'][1:]:
            move(q)
        move(plan['down'], 0.6)
        closed = np.array(plan['down'])
        while not held[0] and closed[5] > 0.05:
            closed[5] -= 0.02
            send(closed)
            rest(0.02)
        closed[5] -= 0.15
        send(closed)
        rest(0.3)
        if not held[0]:
            move.last = closed
            event('Missed: open, go up, try again')
            move(plan['down'])
            move(plan['go'][-1])
            return False
        move.last = closed
        event(texts[1])
        for q in [plan['up'], *plan['carry'][1:]]:
            move([*q[:5], closed[5]], 0.7)
        rest(0.2)
        kept = held[0]
        opened = np.array([*plan['carry'][-1][:5], plan['home'][0][5]])
        event(texts[2])
        move(opened, 1.5)
        rest(0.5)
        for q in plan['home'][1:]:
            move(q)
        rest(0.3)
        return kept

    done, asked = 0, 0
    event('Start')
    for k, (x, y) in enumerate(GROUND):
        asked += 1
        spawn(f'apple_g{k}', x, y, 0.0375, 0.075)
        rest(0.5)
        texts = ('Go to the apple', 'Carry it to the crate', 'Let it go, it rolls forward')
        ok = transfer(f'apple_g{k}', DROP, texts) or transfer(f'apple_g{k}', DROP, texts)     # one more try, as the real robot will
        done += ok and f'apple_g{k}' in in_crate()
    for k in range(args.take_out):
        asked += 1
        inside = in_crate()
        for name in 2 * sorted(inside, key=lambda n: -local(n)[0]):
            if transfer(name, PILES[k % 2], ('Empty the crate: next apple', 'Take it out', f'Put it on pile {k % 2 + 1}')):
                done += name not in in_crate()
                break
    event('End')
    planner.close()
    with open(f'{args.output}/tour.json', 'w') as f:
        json.dump({'moved': int(done), 'asked': asked, 'events': events, 'moves': moves}, f, indent=1)
    lost = [n for n in sizes if local(n)[2] < 0.1 and n.startswith('apple_') and not n.startswith('apple_g')]
    for name in sizes:
        print(name, f'{100 * sizes[name]:.1f} cm at', np.round(local(name), 2).tolist())
    print(f'{done}/{asked} apples moved; on the ground from the crate: {len(lost)} (expected {args.take_out})')
    passed = done == asked and len(lost) == args.take_out
    print('PASS' if passed else 'FAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
