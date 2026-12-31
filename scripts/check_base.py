#!/usr/bin/env python3
"""Fill the crate, drive, brake and pivot; measure the tilt, the apples kept and the localization error.

Run by scripts/check_base.sh. The slope is a tilted gravity: the ground stays flat in the world.
"""
import argparse
import json
import math
import sys
import time

import numpy as np

from applepic_gazebo.orchard import _apple, Apple, build_world_sdf, load_config

from check_crate import APPLES, floor_height, RELEASE, SPOTS

CONFIG = 'src/applepic_gazebo/config/orchard.yaml'
RADIUS, MASS = 0.045, 0.25
STEPS = [('drive', 1.0, 0.0, 3.0), ('brake', 0.0, 0.0, 2.0), ('back', -0.5, 0.0, 2.0), ('brake again', 0.0, 0.0, 2.0),
         ('pivot', 0.0, 1.5, 3.0), ('stop', 0.0, 0.0, 2.0), ('curve', 0.8, 0.8, 4.0), ('end', 0.0, 0.0, 2.0)]
MAX_TILT = 5.0             # deg, more than at rest
MAX_ERROR = 0.10           # m, localization with an RTK-like noise of 2 cm; on flat ground only: on a slope the wheels slip


def write_world(path, slope, downhill, bump=0.0):
    """The orchard without trees, apples and cameras, with gravity tilted by the slope, and three boards `bump` high."""
    config = load_config(CONFIG)
    config['trees'] = []
    lines = build_world_sdf(config, []).split('\n')
    start = next(i for i, line in enumerate(lines) if 'gz-sim-sensors-system' in line)
    del lines[start:start + 3]
    slope, downhill = math.radians(slope), math.radians(downhill)
    along = 9.81 * math.sin(slope)
    gravity = f'{along * math.cos(downhill):.5f} {along * math.sin(downhill):.5f} {-9.81 * math.cos(slope):.5f}'
    world = next(i for i, line in enumerate(lines) if '<world name=' in line)
    lines.insert(world + 1, f'    <gravity>{gravity}</gravity>')
    if bump:
        boards = ''.join(f'<collision name="c{k}"><pose>{x} 0 {bump / 2} 0 0 0</pose><geometry><box><size>0.10 2 {bump}</size></box>'
                         f'</geometry></collision><visual name="v{k}"><pose>{x} 0 {bump / 2} 0 0 0</pose><geometry><box><size>0.10 2 {bump}'
                         '</size></box></geometry><material><ambient>0.5 0.35 0.2 1</ambient><diffuse>0.5 0.35 0.2 1</diffuse></material>'
                         '</visual>' for k, x in enumerate((1.7, 2.1, 2.5)))
        end = next(i for i, line in enumerate(lines) if '</world>' in line)
        lines.insert(end, f'<model name="boards"><static>true</static><link name="link">{boards}</link></model>')
    with open(path, 'w') as f:
        f.write('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-world', help='only write the world, and stop')
    parser.add_argument('--seed', type=int, default=0, help='places of the apples in the crate')
    parser.add_argument('--slope', type=float, default=0.0)
    parser.add_argument('--downhill', type=float, default=0.0)
    parser.add_argument('--bump', type=float, default=0.0, help='m: height of three boards across the way')
    parser.add_argument('--output', default='artifacts/check_base/result.json')
    args = parser.parse_args()
    if args.write_world:
        write_world(args.write_world, args.slope, args.downhill, args.bump)
        return 0

    from geometry_msgs.msg import Twist
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Int32

    rclpy.init()
    node = rclpy.create_node('check_base')
    latest, count, truth, estimate = {}, [None], [], []
    commands = node.create_publisher(Twist, '/cmd_vel', 1)

    def pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        return (msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec, p.x, p.y, 2 * math.atan2(q.z, q.w))

    node.create_subscription(Odometry, '/odom', lambda msg: truth.append(pose(msg)), 50)
    node.create_subscription(Odometry, '/localization/odom', lambda msg: estimate.append(pose(msg)), 50)
    node.create_subscription(Int32, '/basket/count', lambda msg: count.__setitem__(0, msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    gz = GzNode()
    tilts, clock, apples = [], [0.0], {}

    def on_poses(msg):
        clock[0] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        for p in msg.pose:
            if p.name.startswith('apple_'):
                apples[p.name] = p.position
            if p.name == 'applepic':
                q = p.orientation
                latest['robot'] = p
                tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x**2 + q.y**2))))))

    gz.subscribe(Pose_V, '/world/orchard/pose/info', on_poses)

    def now():
        return clock[0]      # from gz: /clock comes 1000 times per second, too often for this node

    def wait(condition, seconds, what):
        end = time.monotonic() + seconds
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() > end:
                sys.exit(f'FAIL: {what}')

    wait(lambda: 'robot' in latest and estimate and count[0] is not None and now() > 3.0, 60, 'simulation not ready')
    if tilts[-1] > 10.0:
        sys.exit(f'FAIL: the robot tipped over while standing still ({tilts[-1]:.0f} deg)')
    before, start = latest['robot'].position.x, now()
    wait(lambda: now() > start + 0.5, 20, 'the clock stopped')
    if abs(latest['robot'].position.x - before) > 0.02:
        sys.exit('FAIL: the robot slides down the slope while standing still')
    robot = latest['robot']
    yaw = 2 * math.atan2(robot.orientation.z, robot.orientation.w)
    config = {**load_config(CONFIG)['apples'], 'radius': RADIUS, 'mass': MASS}
    rng = np.random.default_rng(args.seed)

    def crate_place(p):
        dx, dy = p.x - robot.position.x, p.y - robot.position.y
        return math.cos(yaw) * dx + math.sin(yaw) * dy, math.cos(yaw) * dy - math.sin(yaw) * dx

    for k in range(APPLES):
        # Where there is the most room: an apple let go on top of the others can roll or jump over the front wall
        x, y = max(rng.permutation(SPOTS), key=lambda s: min((math.dist(s, crate_place(p)) for p in list(apples.values())), default=1.0))
        x, y = x + rng.uniform(-0.01, 0.01), y + rng.uniform(-0.01, 0.01)
        height = floor_height(x) + RADIUS + (RELEASE if y < 0 else 0.02)       # low under the folded arm
        apple = Apple(f'apple_{k}', 0, robot.position.x + math.cos(yaw) * x - math.sin(yaw) * y,
                      robot.position.y + math.sin(yaw) * x + math.cos(yaw) * y)
        sdf = _apple(apple, config).replace(f'{apple.y} {RADIUS} 0 0 0</pose>', f'{apple.y} {height} 0 0 0</pose>')
        request = EntityFactory(sdf=f'<sdf version="1.9">{sdf}</sdf>')
        gz.request('/world/orchard/create', request, EntityFactory, Boolean, 2000)
        start = now()
        wait(lambda: now() > start + 0.8, 20, 'the clock stopped')
    end = time.monotonic() + 8
    while count[0] != APPLES and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    if count[0] != APPLES:
        for name, p in sorted(apples.items()):
            print(f'{name}: x, y {np.round(crate_place(p), 2).tolist()}, z {p.z:.2f}')
        sys.exit(f'FAIL: {count[0]} apples in the crate instead of {APPLES}')
    start = now()
    wait(lambda: now() > start + 1.0, 20, 'the clock stopped')
    rest, result = tilts[-1], {'tilt_at_rest_deg': round(tilts[-1], 2), 'extra_tilt_deg': {}}
    begun = {}
    for name, speed, turn, seconds in STEPS:
        start, first = now(), len(tilts)
        begun[name] = start
        while now() < start + seconds:
            command = Twist()
            command.linear.x, command.angular.z = speed, turn
            commands.publish(command)
            rclpy.spin_once(node, timeout_sec=0.02)
        result['extra_tilt_deg'][name] = round(max(tilts[first:]) - rest, 2)
    real = np.array(truth)
    times = np.array([t for t, *_ in estimate if real[0, 0] < t < real[-1, 0]])
    errors = [math.hypot(x - np.interp(t, real[:, 0], real[:, 1]), y - np.interp(t, real[:, 0], real[:, 2]))
              for t, x, y, _ in estimate if real[0, 0] < t < real[-1, 0]]
    result |= {'apples_kept': count[0], 'driven_m': round(float(np.hypot(*np.diff(real[:, 1:3], axis=0).T).sum()), 2),
               'localization_error_by_step_m': {
                   name: round(max((e for t, e in zip(times, errors) if t0 <= t < t0 + seconds), default=0.0), 3)
                   for (name, _, _, seconds), t0 in zip(STEPS, begun.values())},
               'localization_error_mean_m': round(float(np.mean(errors)), 3),
               'localization_error_max_m': round(float(np.max(errors)), 3)}
    result['passed'] = (max(result['extra_tilt_deg'].values()) < (MAX_TILT if not args.bump else 3 * MAX_TILT) and count[0] == APPLES
                        and result['driven_m'] > 4.0
                        and (args.slope > 0 or args.bump > 0 or result['localization_error_max_m'] < MAX_ERROR))
    with open(args.output, 'w') as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result))
    print('PASS' if result['passed'] else 'FAIL')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
