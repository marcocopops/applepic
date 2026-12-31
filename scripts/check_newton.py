#!/usr/bin/env python3
"""Checks of the realistic world (sim_newton/) through its ROS topics. Starts and stops the world itself.

  scripts/check_newton.py drive [--localization gps]   a square driven blind: odometry and localization against the true pose (~40 s, no GPU)
  scripts/check_newton.py pick [--seed n --count 10]   apples given to /pick one after the other, as scripts/check_skill_pick.sh does in Gazebo;
                                                       only friction holds them (GPU)

Run it with ROS and the workspace sourced. Several at once: one ROS_DOMAIN_ID and one --output folder each.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'src/applepic_gazebo/config/orchard_real.yaml'
POLICY = ROOT / 'learning/policies/pick_crate.json'


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def flat(pose):
    """x, y, yaw of an Odometry pose or of a Transform."""
    place, q = (pose.position, pose.orientation) if hasattr(pose, 'position') else (pose.translation, pose.rotation)
    return np.array([place.x, place.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))])


def between(a, b):
    """Pose b seen from pose a (x, y, yaw)."""
    dx, dy = b[:2] - a[:2]
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, math.remainder(b[2] - a[2], 2 * math.pi)])


class Check:
    """The running world, and what it publishes."""

    def __init__(self, args, launch_args, world_args):
        self.args, self.out = args, Path(args.output).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.log = open(self.out / 'sim.log', 'w')
        self.world = subprocess.Popen(
            ['ros2', 'launch', 'applepic_bringup', 'sim_newton.launch.py', f'orchard_config:={args.config}', f'rtf:={args.rtf}', *launch_args,
             f'world_args:=--out {self.out} {world_args}'], stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        self.node = rclpy.create_node('check_newton')
        self.last, self.truth, self.tilt = {}, {}, {}
        for topic, kind in (('/odom', Odometry), ('/wheel_odom', Odometry), ('/localization/odom', Odometry), ('/joint_states', JointState)):
            self.node.create_subscription(kind, topic, lambda msg, topic=topic: self.last.__setitem__(topic, msg), 10)
        self.node.create_subscription(TFMessage, '/world/poses', self._on_poses, 10)

    def _on_poses(self, msg):
        self.now = seconds(msg.transforms[0].header.stamp)
        self.truth = {t.child_frame_id: t.transform for t in msg.transforms}

    def wait(self, condition, limit, what):
        end = time.monotonic() + limit
        while not condition():
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.world.poll() is not None or time.monotonic() > end:
                sys.exit(f'FAIL: {what} (see {self.out}/sim.log)')

    def sleep(self, duration):
        """Simulated seconds."""
        end = self.now + duration
        self.wait(lambda: self.now >= end, 60 + 20 * duration, 'the simulated time does not advance')

    def stop(self):
        try:
            os.killpg(self.world.pid, signal.SIGINT)
            self.world.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(self.world.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def save(self, result):
        (self.out / 'result.json').write_text(json.dumps(result, indent=2))


def drive(args):
    check = Check(args, [f'localization:={args.localization}', 'x:=2.0', 'y:=1.6'], '--trees 1 --no-images')
    try:
        check.wait(lambda: check.truth and len(check.last) == 4, 60, 'topics missing')
        check.sleep(1.0)
        command = check.node.create_publisher(Twist, '/cmd_vel', 10)
        names = {'odom': '/odom', 'wheels': '/wheel_odom', 'localization': '/localization/odom'}
        first = {name: flat(check.last[topic].pose.pose) for name, topic in names.items()}
        start, path = flat(check.truth['base_footprint']), []
        worst = dict.fromkeys(names, 0.0)
        for _ in range(4):
            for linear, angular, duration in ((0.4, 0.0, 3.0), (0.0, 0.0, 0.6), (0.0, 0.6, math.pi / 2 / 0.6), (0.0, 0.0, 0.6)):
                msg = Twist()
                msg.linear.x, msg.angular.z = linear, angular
                command.publish(msg)
                end = check.now + duration
                while check.now < end:
                    check.wait(lambda now=check.now: check.now > now, 20, 'no true pose')
                    true = flat(check.truth['base_footprint'])
                    path.append(true.tolist())
                    for name, topic in names.items():
                        # `odom` and `localization` are in the frame of the orchard, the wheels in the one of the start
                        pose = flat(check.last[topic].pose.pose)
                        error = between(first[name], pose)[:2] - between(start, true)[:2] if name == 'wheels' else pose[:2] - true[:2]
                        worst[name] = max(worst[name], float(np.linalg.norm(error)))
        check.sleep(1.0)
        true = flat(check.truth['base_footprint'])
        turned = {name: math.degrees(between(first[name], flat(check.last[topic].pose.pose))[2] - between(start, true)[2]) for name, topic in names.items()}
    finally:
        check.stop()
    result = {'length_m': float(np.sum(np.linalg.norm(np.diff(np.array(path)[:, :2], axis=0), axis=1))), 'largest_error_m': worst,
              'end_from_start': between(start, true).tolist(), 'yaw_error_deg': turned, 'localization': args.localization, 'path': path}
    # The last /odom may be 1/30 s older than the true pose: 2 cm at 0.4 m/s
    result['passed'] = worst['odom'] < 0.025 and worst['localization'] < 0.10 and result['length_m'] > 4.0
    check.save(result)
    print(json.dumps({k: v for k, v in result.items() if k != 'path'}))
    return result['passed']


def in_crate(point, numbers):
    c, s = math.cos(math.radians(numbers['crate_tilt_deg'])), math.sin(math.radians(numbers['crate_tilt_deg']))
    x, y, z = point - np.array(numbers['crate_origin'])
    (x0, y0, z0), (x1, y1, _) = numbers['crate_inner']
    a, up = c * x - s * z, s * x + c * z
    return bool(x0 < a < x1 and y0 < y < y1 and up > z0 and not (a > numbers['crate_notch'][0] and y > numbers['crate_notch'][1]))


def pick(args):
    from applepic_interfaces.action import Pick
    from applepic_skills.kinematics import quat_matrix
    import yaml
    numbers = json.loads(POLICY.read_text())
    film = (f'--view {args.view}' if args.view else '') + f' --pad-friction {args.pad_friction}'
    check = Check(args, ['pick:=true', f'look:={args.look}', *([f'record:={args.output}'] if args.record else [])], f'--bench {args.count} --seed {args.seed} {film}')
    rng = np.random.default_rng(args.seed)
    low, high = np.array(numbers['pick_zone']).T
    results = []

    def in_robot(name):
        base, apple = check.truth['base_footprint'], check.truth[name].translation
        turn = quat_matrix(np.array([base.rotation.x, base.rotation.y, base.rotation.z, base.rotation.w]))
        return turn.T @ (np.array([apple.x, apple.y, apple.z]) - [base.translation.x, base.translation.y, base.translation.z])
    try:
        client = ActionClient(check.node, Pick, 'pick')
        place = check.node.create_publisher(TransformStamped, '/world/place', 10)
        check.wait(lambda: check.truth and '/joint_states' in check.last and client.server_is_ready(), 90, 'world or /pick not ready')
        check.sleep(1.0)
        manifest = {a['name']: a for a in yaml.safe_load((check.out / 'apples.yaml').read_text())['apples']}
        for k in range(args.count):
            name = f'apple_{k}'
            apple, base = manifest[name], check.truth['base_footprint']
            x, y, yaw = flat(base)
            for _ in range(20):          # until it rests inside the zone: the ground is uneven, an apple put down may roll away
                spot = low + rng.random(2) * (high - low)
                msg = TransformStamped(child_frame_id=name)
                t, q = msg.transform.translation, msg.transform.rotation
                t.x = x + math.cos(yaw) * spot[0] - math.sin(yaw) * spot[1]
                t.y = y + math.sin(yaw) * spot[0] + math.cos(yaw) * spot[1]
                t.z = base.translation.z + apple['diameter'] / 2 + 0.02          # it falls by about 2 cm
                turn = rng.normal(size=4)
                q.x, q.y, q.z, q.w = (turn / np.linalg.norm(turn)).tolist()
                place.publish(msg)
                check.sleep(0.3)
                for _ in range(20):
                    before = in_robot(name)
                    check.sleep(0.25)
                    if np.linalg.norm(in_robot(name) - before) < 0.0005:
                        break
                spot = in_robot(name)
                if (low <= spot[:2]).all() and (spot[:2] <= high).all():
                    break
            direction = rng.normal(size=3)
            goal = Pick.Goal(in_crate=sum(in_crate(in_robot(r['apple']), numbers) for r in results))
            goal.apple.header.frame_id = 'base_footprint'
            goal.apple.point.x, goal.apple.point.y, goal.apple.point.z = map(
                float, spot + direction / np.linalg.norm(direction) * rng.random() * args.camera_error)
            phases, begin = [], check.now
            sent = client.send_goal_async(goal, feedback_callback=lambda msg, phases=phases: phases.append((round(check.now, 2), msg.feedback.phase)))
            check.wait(sent.done, 20, 'no answer to the goal')
            if not sent.result().accepted:
                results.append({'apple': name, 'skin': apple['variant'], 'place': spot.round(3).tolist(), 'message': 'goal rejected', 'believed': False})
                continue
            answer = sent.result().get_result_async()
            check.wait(lambda: answer.done() or check.now - begin > 150, 200, 'the simulation stopped')
            if not answer.done():
                joints = check.last['/joint_states']
                sys.exit(f'FAIL: the pick does not end. {phases}, joints {np.round(joints.position, 3).tolist()}, speeds {np.round(joints.velocity, 3).tolist()}')
            result = answer.result().result
            check.sleep(0.3)
            seen = np.array([result.seen.x, result.seen.y, result.seen.z])
            results.append({
                'apple': name, 'diameter_cm': round(100 * apple['diameter'], 1), 'skin': apple['variant'], 'place': spot.round(3).tolist(),
                'believed': result.success, 'message': result.message, 'duration_s': round(result.duration, 1),
                'look_error_mm': round(1000 * float(np.linalg.norm(seen - spot)), 1) if seen.any() else None,
                'size_error_mm': round(1000 * (result.seen_diameter - apple['diameter']), 1) if seen.any() else None,
                'end': in_robot(name).round(3).tolist(), 'phases': [(round(begin, 2), 'start'), *phases, (round(check.now, 2), 'end')]})
            print(json.dumps(results[-1]), flush=True)
            check.save({'finished': False, 'picks': results})
        check.sleep(0.5)
        for result in results:
            result['in_crate'] = in_crate(in_robot(result['apple']), numbers)
    finally:
        check.stop()
    count = sum(r['in_crate'] for r in results)
    passed = count >= 0.8 * args.count
    check.save({'in_crate': count, 'count': args.count, 'seed': args.seed, 'passed': passed, 'picks': results})
    print(f'{"PASS" if passed else "FAIL"}: {count}/{args.count} apples in the crate')
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('check', choices=('drive', 'pick'))
    parser.add_argument('--config', default=str(CONFIG))
    parser.add_argument('--output', default=None)
    parser.add_argument('--rtf', type=float, default=1.0)
    parser.add_argument('--localization', choices=('truth', 'gps'), default='truth')
    parser.add_argument('--seed', type=int, default=6)
    parser.add_argument('--count', type=int, default=10)
    parser.add_argument('--camera-error', type=float, default=0.02, help='m, largest error of the place given to /pick')
    parser.add_argument('--pad-friction', type=float, default=1.0, help='of the fingers on an apple; training: 0.6 to 1.3')
    parser.add_argument('--look', default='true', help='false: no measurement by the wrist camera')
    parser.add_argument('--record', action='store_true', help='one .npz per pick')
    parser.add_argument('--view', help='film camera, see sim_newton/scripts/ros_world.py --view')
    args = parser.parse_args()
    args.output = os.path.abspath(args.output or ROOT / 'artifacts' / f'newton_{args.check}')
    return 0 if {'drive': drive, 'pick': pick}[args.check](args) else 1


if __name__ == '__main__':
    sys.exit(main())
