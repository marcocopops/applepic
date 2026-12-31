#!/usr/bin/env python3
"""Spawn apples of 6 to 9 cm in front of the stopped robot, call /pick for each, count those in the crate according to gz.

The place given to /pick is up to 2 cm off and the size is not given, as after a look from the head camera only.

Run by scripts/check_skill_pick.sh. Writes result.json, and truth.npz: apple in the robot frame during each pick.
"""
import argparse
import json
import os
import random
import sys
import time

import numpy as np

from applepic_gazebo.apple_shape import draw_shape, write_apple
from applepic_gazebo.orchard import _apple, _lawn, Apple, build_world_sdf, load_config, write_assets

CONFIG = 'src/applepic_gazebo/config/orchard.yaml'
POLICY = 'learning/policies/pick_crate.json'
SIZES = (0.06, 0.065, 0.07, 0.075, 0.08, 0.085, 0.09)


def write_world(path, config_path, seed):
    """The orchard without trees and apples; the grass of the config, if any, all around the robot."""
    config = load_config(config_path)
    lawn = 'lawn' in config.get('grass', {})
    if lawn:            # grass under the apples, not the blue plate of the depot
        config['depot']['position'] = [-5.0, 0.0]
    sdf = build_world_sdf({**config, 'trees': []}, [])
    if lawn:
        assets = os.path.splitext(path)[0] + '_assets'
        lawn = {**config['grass']['lawn'], 'ring': [0.0, 1.0]}
        write_assets({**config, 'seed': seed, 'trees': [[0.3, 0.0]], 'grass': {**config['grass'], 'lawn': lawn}}, [], assets)
        sdf = sdf.replace('\n  </world>', _lawn(0, assets) + '\n  </world>')
    with open(path, 'w') as f:
        f.write(sdf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-world', help='only write the world, and stop')
    parser.add_argument('--output', default='artifacts/skill_pick')
    parser.add_argument('--config', default=CONFIG, help='orchard_real.yaml: apples that are all different, in its grass')
    parser.add_argument('--count', type=int, default=10)
    parser.add_argument('--required', type=float, default=0.8)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--camera-error', type=float, default=0.02,
                        help='m: largest error of the position given to /pick, in a random direction')
    args = parser.parse_args()
    if args.write_world:
        write_world(args.write_world, args.config, args.seed)
        return 0

    from applepic_interfaces.action import Pick
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    import rclpy
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    with open(POLICY) as f:
        numbers = json.load(f)
    apple_config = load_config(args.config)['apples']
    rng, shape_rng = np.random.default_rng(args.seed), random.Random(args.seed)
    rclpy.init()
    node = rclpy.create_node('check_skill_pick')
    client = ActionClient(node, Pick, 'pick')
    joints, holder, poses, truth = [], [], {}, []
    node.create_subscription(JointState, '/joint_states', lambda msg: joints.append(1) if not joints else None, 10)
    # Published once `apple_holder` is connected to Gazebo
    node.create_subscription(Bool, '/gripper/holding', lambda msg: holder.append(1) if not holder else None, 10)
    gz = GzNode()

    def in_robot(name):
        robot, apple = poses['applepic'], poses[name]
        q = robot.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        dx, dy = apple.position.x - robot.position.x, apple.position.y - robot.position.y
        return np.array([np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy,
                         apple.position.z - robot.position.z])

    def in_crate(name):
        # No upper limit: an apple may rest on others.
        c, s = np.cos(np.radians(numbers['crate_tilt_deg'])), np.sin(np.radians(numbers['crate_tilt_deg']))
        x, y, z = in_robot(name) - numbers['crate_origin']
        (x0, y0, z0), (x1, y1, _) = numbers['crate_inner']
        a, up = c * x - s * z, s * x + c * z
        return bool(x0 < a < x1 and y0 < y < y1 and up > z0 and not (a > numbers['crate_notch'][0] and y > numbers['crate_notch'][1]))

    def pitch():
        q = poses['applepic'].orientation
        return np.degrees(np.arcsin(2 * (q.w * q.y - q.z * q.x)))

    current, clock = [None], [0.0]

    def on_poses(msg):
        poses.update({p.name: p for p in msg.pose if p.name == 'applepic' or p.name.startswith('apple_')})
        clock[0] = round(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec, 2)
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

    wait(lambda: joints and holder and 'applepic' in poses and client.server_is_ready(), 60, 'simulation or /pick not ready')
    time.sleep(2.0)     # the robot settles on its wheels
    low, high = np.array(numbers['pick_zone']).T
    results = []
    for k in range(args.count):
        name, radius, shape = f'apple_{k}', float(rng.choice(SIZES)) / 2, None
        if 'shape' in apple_config:
            shape = draw_shape(shape_rng, apple_config)
            radius = shape.diameter / 2
            write_apple(args.output, name, shape, apple_config)
        config = {**apple_config, 'radius': radius, 'mass': 0.25 * (radius / 0.045)**3}
        # Drawn in the robot frame. The robot stands still near the origin, but not exactly there.
        spot = np.append(low + rng.random(2) * (high - low), radius)
        robot = poses['applepic']
        poses[name] = robot
        q = robot.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        x = robot.position.x + np.cos(yaw) * spot[0] - np.sin(yaw) * spot[1]
        y = robot.position.y + np.sin(yaw) * spot[0] + np.cos(yaw) * spot[1]
        del poses[name]
        request = EntityFactory(sdf=f'<sdf version="1.9">{_apple(Apple(name, 0, x, y, shape=shape), config, args.output)}</sdf>')
        gz.request('/world/orchard/create', request, EntityFactory, Boolean, 2000)
        wait(lambda: name in poses, 10, f'{name} not spawned')
        time.sleep(0.3)
        place = in_robot(name)
        direction = rng.normal(size=3)
        error = direction / np.linalg.norm(direction) * rng.random() * args.camera_error
        goal = Pick.Goal(in_crate=sum(in_crate(r['apple']) for r in results))
        goal.apple.header.frame_id = 'base_footprint'
        goal.apple.point.x, goal.apple.point.y, goal.apple.point.z = map(float, place + error)
        current[0] = name
        phases = []             # (simulated time, phase), for the film
        sent = client.send_goal_async(goal, feedback_callback=lambda msg, phases=phases: phases.append(
            (clock[0], msg.feedback.phase)))
        wait(sent.done, 10, 'no answer to the goal')
        if not sent.result().accepted:
            sys.exit(f'FAIL: goal {place} rejected')
        answer = sent.result().get_result_async()
        wait(answer.done, 120, 'the pick does not end')
        result = answer.result().result
        time.sleep(0.3)
        current[0] = None
        seen = np.array([result.seen.x, result.seen.y, result.seen.z])
        results.append({'apple': name, 'diameter_cm': round(200 * radius, 1), 'skin': shape.skin if shape else None, 'place': place.round(3).tolist(), 'believed': result.success,
                        'look_error_mm': round(1000 * float(np.linalg.norm(seen - place)), 1) if seen.any() else None,
                        'size_error_mm': round(1000 * (result.seen_diameter - 2 * radius), 1) if seen.any() else None,
                        'message': result.message, 'duration_s': round(result.duration, 1),
                        'phases': [*phases, (clock[0], 'end')]})
        print(json.dumps({**results[-1], 'end': in_robot(name).round(3).tolist()}), flush=True)
    time.sleep(0.5)
    for result in results:
        result['in_crate'] = in_crate(result['apple'])
    count = sum(result['in_crate'] for result in results)
    passed = count >= args.required * args.count
    np.savez_compressed(os.path.join(args.output, 'truth.npz'), truth=np.array(truth))
    with open(os.path.join(args.output, 'result.json'), 'w') as f:
        json.dump({'in_crate': count, 'count': args.count, 'seed': args.seed, 'camera_error_m': args.camera_error,
                   'passed': passed, 'picks': results}, f, indent=2)
    print(f'{"PASS" if passed else "FAIL"}: {count}/{args.count} apples in the crate')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
