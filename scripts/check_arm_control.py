#!/usr/bin/env python3
"""Send 5 joint targets to the arm and compare /joint_states with them; draw the camera footprint on an image.

Run by scripts/check_arm_control.sh, with the sim running. Writes artifacts/arm_control.json and
artifacts/arm_stowed_view.png (image of the front camera, arm folded, footprint used by coverage.py in blue).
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

from applepic_mission.coverage import CameraParams, camera_footprint

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
STOWED = [-1.815142, -0.214675, -1.331686, -0.256563, 0.0, 0.0]
TARGETS = {   # poses of a pick recorded in Isaac Lab
    'above the apple': [0.11, 0.43, 0.06, 0.67, 0.0, 1.08],
    'lift': [0.46, 0.70, 0.30, 0.32, 0.0, 0.75],
    'carry': [-0.37, -0.97, -0.33, -0.24, 1.68, 0.74],
    'above the basket': [-0.26, -0.94, -1.32, -1.20, -1.63, 0.57],
    'stowed': STOWED,
}
TOLERANCE = math.radians(2.0)
SETTLE = 4.0   # s, sim time given to each target


def footprint_pixels():
    cam = CameraParams()
    f = (cam.width / 2) / math.tan(cam.hfov / 2)
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)
    pixels = []
    for x, y in camera_footprint(cam):
        dx, dz = x - cam.x, cam.plane_z - cam.z
        depth, up = dx * c - dz * s, dx * s + dz * c
        pixels.append((cam.width / 2 - f * y / depth, cam.height / 2 - f * up / depth))
    return np.array(pixels).round().astype(np.int32)


def main():
    rclpy.init()
    node = rclpy.create_node('check_arm_control', parameter_overrides=[Parameter('use_sim_time', value=True)])
    joints, images = {}, []

    def on_joints(msg):
        joints.update(zip(msg.name, zip(msg.position, msg.velocity)))

    node.create_subscription(JointState, '/joint_states', on_joints, 10)
    node.create_subscription(Image, '/camera/image_raw', lambda msg: images.append(msg) or images.__delitem__(
        slice(0, -1)), 1)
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

    spin(20.0, lambda: set(JOINTS) <= set(joints) and images and commands.get_subscription_count() > 0)
    if not (set(JOINTS) <= set(joints) and images and commands.get_subscription_count()):
        sys.exit(f'FAIL: joints {sorted(joints)}, images {len(images)}, '
                 f'controller {commands.get_subscription_count()}')
    results = {'stowed at start': {'error_deg': [round(math.degrees(e), 2) for e in errors(STOWED)]}}
    image = CvBridge().imgmsg_to_cv2(images[-1], desired_encoding='bgr8').copy()
    cv2.polylines(image, [footprint_pixels()], True, (255, 0, 0), 1)
    cv2.imwrite('artifacts/arm_stowed_view.png', image)

    passed = max(map(abs, errors(STOWED))) < TOLERANCE
    for name, target in TARGETS.items():
        start = now()
        settled = []

        def reached():
            if max(map(abs, errors(target))) > TOLERANCE:
                settled.clear()
            elif not settled:
                settled.append(now() - start)
            return False

        commands.publish(Float64MultiArray(data=target))
        spin(SETTLE, reached)
        error = errors(target)
        passed &= max(map(abs, error)) < TOLERANCE
        results[name] = {'error_deg': [round(math.degrees(e), 2) for e in error],
                         'time_s': round(settled[0], 2) if settled else None}
    for name, result in results.items():
        print(f'{name:18s}', result)
    with open('artifacts/arm_control.json', 'w') as f:
        json.dump({'joints': JOINTS, 'tolerance_deg': 2.0, 'passed': bool(passed), 'targets': results}, f, indent=2)
    print('PASS' if passed else 'FAIL')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
