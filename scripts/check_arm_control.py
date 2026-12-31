#!/usr/bin/env python3
"""Move the arm through the places of a pick, compare /joint_states with the targets, save what both cameras see.

Run by scripts/check_arm_control.sh, with the sim running. Writes artifacts/arm_control.json, and for each place
artifacts/arm_<place>_{head,wrist}.png.
"""
import json
import math
import sys

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
FOLDED = [-1.7959, -1.2933, -1.2654, -1.1502, 0.0942, 0.0]
TARGETS = [   # free of collision between two lines: paths of learning/scripts/crate_arm.py, empty crate
    ('above the pick zone', [-1.420, 0.639, 0.229, 0.739, -1.654, 1.134]),
    ('in the pick zone', [-1.421, 0.977, 0.090, 0.541, -1.571, 1.134]),
    ('up with an apple', [-1.420, 0.639, 0.229, 0.739, -1.654, 0.785]),
    ('to the crate 1', [-0.308, -0.232, -0.251, 0.450, -1.346, 0.785]),
    ('above the crate', [1.045, -0.332, 0.195, 1.484, 0.000, 0.785]),
    ('back 1', [1.045, -0.332, 0.195, 1.484, 0.000, 1.134]),
    ('folded once', [-1.796, -1.293, -1.265, -1.150, 0.094, 0.000]),
    ('above an apple of the crate', [0.349, -0.100, -0.034, 1.523, 0.461, 1.134]),
    ('in the crate', [0.356, -0.070, 0.300, 1.169, 0.524, 1.134]),
    ('out of the crate', [0.349, -0.100, -0.034, 1.523, 0.461, 0.785]),
    ('above the left pile', [0.595, -1.693, -1.585, -1.344, 2.356, 0.785]),
    ('home 1', [0.595, -1.693, -1.585, -1.344, 2.356, 1.134]),
    ('home 2', [-0.814, -1.342, -0.753, -0.913, 0.827, 0.321]),
    ('folded', FOLDED),
]
TOLERANCE = math.radians(2.0)
MOVE = 2.0     # s, sim time of the straight joint line to each target
SETTLE = 1.5   # s, then to settle


def main():
    rclpy.init()
    node = rclpy.create_node('check_arm_control', parameter_overrides=[Parameter('use_sim_time', value=True)])
    joints, images = {}, {}

    def on_joints(msg):
        joints.update(zip(msg.name, zip(msg.position, msg.velocity)))

    node.create_subscription(JointState, '/joint_states', on_joints, 10)
    for camera, topic in (('head', '/camera/image_raw'), ('wrist', '/wrist_camera/image_raw')):
        node.create_subscription(Image, topic, lambda msg, camera=camera: images.update({camera: msg}), 1)
    commands = node.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def spin(seconds, until=lambda: False):
        end = None
        for _ in range(100000):
            rclpy.spin_once(node, timeout_sec=0.05)
            if now() > 0 and end is None:
                end = now() + seconds
            if until() or (end is not None and now() > end):
                return

    def errors(target):
        return [joints[name][0] - value for name, value in zip(JOINTS, target)]

    spin(20.0, lambda: set(JOINTS) <= set(joints) and len(images) == 2 and commands.get_subscription_count() > 0)
    if not (set(JOINTS) <= set(joints) and len(images) == 2 and commands.get_subscription_count()):
        sys.exit(f'FAIL: joints {sorted(joints)}, cameras {sorted(images)}, '
                 f'controller {commands.get_subscription_count()}')
    def save(name):
        for camera, msg in images.items():
            image = CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8')
            cv2.imwrite(f"artifacts/arm_{name.replace(' ', '_')}_{camera}.png", image)

    results = {'folded at start': {'error_deg': [round(math.degrees(e), 2) for e in errors(FOLDED)]}}
    passed = max(map(abs, errors(FOLDED))) < TOLERANCE
    save('at_start')
    previous = np.array(FOLDED)
    for name, target in TARGETS:
        start = now()

        def ramp():
            part = min((now() - start) / MOVE, 1.0)
            commands.publish(Float64MultiArray(data=(previous + part * (np.array(target) - previous)).tolist()))
            return False

        spin(MOVE + SETTLE, ramp)
        error = errors(target)
        passed &= max(map(abs, error)) < TOLERANCE
        results[name] = {'error_deg': [round(math.degrees(e), 2) for e in error], 'sim_s': [round(start, 2), round(now(), 2)]}
        save(name)
        previous = np.array(target)
    for name, result in results.items():
        print(f'{name:22s}', result)
    with open('artifacts/arm_control.json', 'w') as f:
        json.dump({'joints': JOINTS, 'tolerance_deg': 2.0, 'passed': bool(passed), 'targets': results}, f, indent=2)
    print('PASS' if passed else 'FAIL')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
