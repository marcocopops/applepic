#!/usr/bin/env python3
"""Spawn apples in front of the stopped robot, call /pick for each, count those in the basket according to gz.

Run by scripts/check_skill_pick.sh. Writes result.json, and truth.npz: apple in the robot frame during each pick.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

from applepic_gazebo.orchard import _apple, Apple, build_world_sdf, load_config

CONFIG = 'src/applepic_gazebo/config/orchard.yaml'
POLICY = 'learning/policies/pick_apple_robust.json'


def write_world(path):
    """The orchard without apples, and without cameras: no rendering."""
    config = load_config(CONFIG)
    config['trees'] = []
    lines = build_world_sdf(config, []).split('\n')
    start = next(i for i, line in enumerate(lines) if 'gz-sim-sensors-system' in line)
    del lines[start:start + 3]
    assert not any('render_engine' in line for line in lines)
    with open(path, 'w') as f:
        f.write('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-world', help='only write the world, and stop')
    parser.add_argument('--output', default='artifacts/skill_pick')
    parser.add_argument('--count', type=int, default=10)
    parser.add_argument('--required', type=float, default=0.8)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--camera-error', type=float, default=0.0,
                        help='m: largest error of the position given to /pick, in a random direction')
    args = parser.parse_args()
    if args.write_world:
        write_world(args.write_world)
        return 0

    from applepic_interfaces.action import Pick
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    import rclpy
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState

    with open(POLICY) as f:
        numbers = json.load(f)
    apple_config = load_config(CONFIG)['apples']
    radius = apple_config['radius']
    rng = np.random.default_rng(args.seed)
    rclpy.init()
    node = rclpy.create_node('check_skill_pick')
    client = ActionClient(node, Pick, 'pick')
    joints, poses, truth = [], {}, []
    node.create_subscription(JointState, '/joint_states', lambda msg: joints.append(1) if not joints else None, 10)
    gz = GzNode()

    def in_robot(name):
        robot, apple = poses['applepic'], poses[name]
        q = robot.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        dx, dy = apple.position.x - robot.position.x, apple.position.y - robot.position.y
        return np.array([np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy,
                         apple.position.z - robot.position.z])

    def pitch():
        q = poses['applepic'].orientation
        return np.degrees(np.arcsin(2 * (q.w * q.y - q.z * q.x)))

    current = [None]

    def on_poses(msg):
        poses.update({p.name: p for p in msg.pose if p.name == 'applepic' or p.name.startswith('apple_')})
        if current[0] in poses:
            truth.append((int(current[0].split('_')[1]),
                          msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec, *in_robot(current[0]), pitch()))

    gz.subscribe(Pose_V, '/world/orchard/pose/info', on_poses)

    def wait(condition, seconds, what):
        end = time.monotonic() + seconds
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() > end:
                sys.exit(f'FAIL: {what}')

    wait(lambda: joints and 'applepic' in poses and client.server_is_ready(), 60, 'simulation or /pick not ready')
    time.sleep(2.0)     # the robot settles on its wheels
    low, high = np.array(numbers['pick_zone']).T
    results = []
    for k in range(args.count):
        name = f'apple_{k}'
        # Drawn in the robot frame. The robot stands still near the origin, but not exactly there.
        spot = np.append(low + rng.random(2) * (high - low), radius)
        robot = poses['applepic']
        poses[name] = robot
        q = robot.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        x = robot.position.x + np.cos(yaw) * spot[0] - np.sin(yaw) * spot[1]
        y = robot.position.y + np.sin(yaw) * spot[0] + np.cos(yaw) * spot[1]
        del poses[name]
        request = EntityFactory(sdf=f'<sdf version="1.9">{_apple(Apple(name, 0, x, y), apple_config)}</sdf>')
        gz.request('/world/orchard/create', request, EntityFactory, Boolean, 2000)
        wait(lambda: name in poses, 10, f'{name} not spawned')
        time.sleep(0.3)
        place = in_robot(name)
        direction = rng.normal(size=3)
        error = direction / np.linalg.norm(direction) * rng.random() * args.camera_error
        goal = Pick.Goal(diameter=2 * radius)
        goal.apple.header.frame_id = 'base_footprint'
        goal.apple.point.x, goal.apple.point.y, goal.apple.point.z = map(float, place + error)
        current[0] = name
        sent = client.send_goal_async(goal)
        wait(sent.done, 10, 'no answer to the goal')
        if not sent.result().accepted:
            sys.exit(f'FAIL: goal {place} rejected')
        answer = sent.result().get_result_async()
        wait(answer.done, 120, 'the pick does not end')
        result = answer.result().result
        time.sleep(0.3)
        current[0] = None
        results.append({'apple': name, 'place': place.round(3).tolist(), 'believed': result.success,
                        'message': result.message, 'duration_s': round(result.duration, 1)})
        print(json.dumps({**results[-1], 'end': in_robot(name).round(3).tolist()}), flush=True)
    time.sleep(0.5)
    # Outer height of the wall and not the inner box: apples may rest on others.
    (x0, y0, z0), (x1, y1, _) = numbers['basket_inner']
    for result in results:
        x, y, z = in_robot(result['apple'])
        result['in_basket'] = bool(x0 < x < x1 and y0 < y < y1 and z > z0)
    count = sum(result['in_basket'] for result in results)
    passed = count >= args.required * args.count
    np.savez_compressed(os.path.join(args.output, 'truth.npz'), truth=np.array(truth))
    with open(os.path.join(args.output, 'result.json'), 'w') as f:
        json.dump({'in_basket': count, 'count': args.count, 'seed': args.seed, 'camera_error_m': args.camera_error,
                   'passed': passed, 'picks': results}, f, indent=2)
    print(f'{"PASS" if passed else "FAIL"}: {count}/{args.count} apples in the basket')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
