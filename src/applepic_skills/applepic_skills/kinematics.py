"""Pose and velocity of the gripper from the joint angles, read from the robot URDF. Quaternions are (x, y, z, w)."""
import math
import xml.etree.ElementTree as ET

import numpy as np


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_conjugate(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_from_rpy(roll, pitch, yaw):
    turn = np.array([0.0, 0.0, 0.0, 1.0])
    for axis, angle in ((2, yaw), (1, pitch), (0, roll)):
        step = np.zeros(4)
        step[axis], step[3] = math.sin(angle / 2), math.cos(angle / 2)
        turn = quat_mul(turn, step)
    return turn


class Arm:
    """Chain from `base` to `tip`. Its revolute joints turn about their own z axis."""

    def __init__(self, urdf, joints, base='base_footprint', tip='gripper_link'):
        root = ET.fromstring(urdf)
        parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')
                   if joint.find('child') is not None}
        chain = []
        while tip != base:
            joint = parents[tip]
            origin = joint.find('origin')
            xyz, rpy = ([float(v) for v in ('0 0 0' if origin is None else origin.get(key, '0 0 0')).split()]
                        for key in ('xyz', 'rpy'))
            index = None
            if joint.get('type') != 'fixed':
                index = list(joints).index(joint.get('name'))
                assert [float(v) for v in joint.find('axis').get('xyz').split()] == [0, 0, 1]
            chain.insert(0, (np.array(xyz), quat_from_rpy(*rpy), index))
            tip = joint.find('parent').get('link')
        self.chain = chain

    def gripper(self, q, dq=None, point=(0.0, 0.0, 0.0)):
        """Position and quaternion of the tip; with `dq` also the velocity of its `point`, and its rotation speed."""
        position, turn = np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])
        axes = []
        for xyz, quaternion, index in self.chain:
            position = position + quat_matrix(turn) @ xyz
            turn = quat_mul(turn, quaternion)
            if index is not None:
                axes.append((index, position, quat_matrix(turn)[:, 2]))
                turn = quat_mul(turn, np.array([0.0, 0.0, math.sin(q[index] / 2), math.cos(q[index] / 2)]))
        if dq is None:
            return position, turn
        target = position + quat_matrix(turn) @ np.asarray(point)
        linear = sum(dq[i] * np.cross(axis, target - origin) for i, origin, axis in axes)
        angular = sum(dq[i] * axis for i, _, axis in axes)
        return position, turn, linear, angular
