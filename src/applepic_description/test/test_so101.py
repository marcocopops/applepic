"""SO-101 arm of the Gazebo robot against the Isaac Lab arm the policy was trained with (no simulator needed).

`so101_reference.json` holds link poses of the Isaac Lab asset on the robot of the training task, written by `learning/scripts/m20_so101_model.py`.
"""
import json
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest

xacro = pytest.importorskip('xacro')

HERE = os.path.dirname(__file__)
PACKAGE = os.path.join(HERE, '..')
JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


@pytest.fixture(scope='module')
def robot():
    return ET.fromstring(xacro.process_file(os.path.join(PACKAGE, 'urdf', 'applepic.urdf.xacro')).toxml())


@pytest.fixture(scope='module')
def reference():
    with open(os.path.join(HERE, 'so101_reference.json')) as f:
        return json.load(f)


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def pose(robot, link, angles):
    """Position and rotation of `link` in base_footprint, walking up the joints of the URDF."""
    position, orientation = np.zeros(3), np.eye(3)
    while link != 'base_footprint':
        joint = next(j for j in robot.findall('joint') if j.find('child') is not None
                     and j.find('child').get('link') == link)
        origin = joint.find('origin')
        xyz = np.array([float(v) for v in origin.get('xyz', '0 0 0').split()])
        r, p, y = (float(v) for v in origin.get('rpy', '0 0 0').split())
        turn = rotation((0, 0, 1), y) @ rotation((0, 1, 0), p) @ rotation((1, 0, 0), r)
        if joint.get('type') == 'revolute':
            axis = [float(v) for v in joint.find('axis').get('xyz').split()]
            turn = turn @ rotation(axis, angles[joint.get('name')])
        position, orientation = xyz + turn @ position, turn @ orientation
        link = joint.find('parent').get('link')
    return position, orientation


def test_forward_kinematics_match_isaac_lab(robot, reference):
    assert reference['joints'] == JOINTS and len(reference['configurations']) == 21   # stowed and 20 random
    for q, positions, rotations in zip(
            reference['configurations'], reference['positions'], reference['rotations']):
        angles = dict(zip(JOINTS, q))
        for link, wanted_position, wanted_rotation in zip(reference['links'], positions, rotations):
            position, orientation = pose(robot, f'{link}_link', angles)
            assert np.linalg.norm(position - wanted_position) < 0.002, (link, q)
            assert np.abs(orientation - wanted_rotation).max() < 0.002, (link, q)


def test_mount(robot):
    # Pan axis of the layout study (D34); at zero the arm points to the right of the robot
    position, _ = pose(robot, 'shoulder_link', dict.fromkeys(JOINTS, 0.0))
    assert position[:2] == pytest.approx([0.12, 0.11], abs=1e-3)
    tip, _ = pose(robot, 'gripper_link', dict.fromkeys(JOINTS, 0.0))
    assert tip[1] < -0.1 and abs(tip[0] - 0.12) < 0.03


def test_wrist_camera_looks_at_the_fingers(robot):
    angles = dict.fromkeys(JOINTS, 0.0)
    grip, turn = pose(robot, 'gripper_link', angles)
    camera, view = pose(robot, 'wrist_camera_link', angles)
    ahead, up = turn.T @ view[:, 0], turn.T @ view[:, 2]
    assert turn.T @ (camera - grip) == pytest.approx([-0.0019, 0.0523, -0.0585], abs=1e-4)
    assert ahead == pytest.approx([0, -0.57, -0.82], abs=0.01) and up == pytest.approx([0, 0.82, -0.57], abs=0.01)


def test_limits_and_folded_pose(robot, reference):
    limits = {j.get('name'): j.find('limit') for j in robot.findall('joint') if j.find('limit') is not None}
    assert [float(limits[n].get('lower')) for n in JOINTS] == pytest.approx(reference['lower'], abs=1e-3)
    assert [float(limits[n].get('upper')) for n in JOINTS] == pytest.approx(reference['upper'], abs=1e-3)
    assert {float(limits[n].get('effort')) for n in JOINTS} == {2.94}
    control = robot.find('ros2_control')
    start = [float(control.find(f"joint[@name='{n}']/state_interface/param").text) for n in JOINTS]
    assert start == pytest.approx(np.radians([-102.9, -74.1, -72.5, -65.9, 5.4, 0.0]), abs=1e-3)
    assert all(low < q < high for low, q, high in zip(reference['lower'], start, reference['upper']))


def test_controller_lists_the_joints_in_the_policy_order():
    with open(os.path.join(PACKAGE, 'config', 'arm_controllers.yaml')) as f:
        assert re.findall(r'^ +- (\w+)$', f.read(), re.M) == JOINTS


def test_links_have_mass_and_mesh_files_exist(robot):
    links = [link for link in robot.findall('link') if link.get('name') in
             [f'{n}_link' for n in ('arm_base', 'shoulder', 'upper_arm', 'lower_arm', 'wrist', 'gripper',
                                    'moving_jaw_so101_v1')]]
    assert len(links) == 7
    assert sum(float(link.find('inertial/mass').get('value')) for link in links) == pytest.approx(0.632, abs=1e-3)
    assert all(float(link.find('inertial/inertia').get('ixx')) > 0 for link in links)
    for mesh in robot.iter('mesh'):
        path = mesh.get('filename').replace('package://applepic_description', PACKAGE)
        assert os.path.getsize(path) < 200_000, path


def test_bumper_names_match_the_order_of_the_collisions(robot):
    # gz lumps the fixed links into base_footprint and numbers their collisions in this order.
    names = [c.get('name') for c in robot.findall("link[@name='base_link']/collision")]
    assert names == ['bumper', 'cabin', 'arm_guard', 'head', 'left_rail', 'right_rail', 'arm_plate', 'left_motor',
                     'right_motor', 'boom']
    watched = [c.text for c in robot.findall(".//sensor[@name='chassis_bumper']/contact/collision")]
    prefix = 'base_footprint_fixed_joint_lump__'
    assert watched == [f'{prefix}bumper_collision', f'{prefix}cabin_collision_1',
                       f'{prefix}arm_guard_collision_2']


def test_finger_sensors_watch_every_collider(robot):
    for finger, name, count in (('fixed', 'gripper', 7), ('moving', 'moving_jaw_so101_v1', 9)):
        colliders = [c.get('name') for c in robot.findall(f"link[@name='{name}_link']/collision")]
        assert colliders == [f'{name}_{i}' for i in range(count)]
        watched = [c.text for c in robot.findall(f".//sensor[@name='{finger}_contact']/contact/collision")]
        assert watched == [f'{name}_link_fixed_joint_lump__{c}_collision' + (f'_{i}' if i else '')
                           for i, c in enumerate(colliders)]


def test_finger_boxes_lie_on_the_contact_face(robot):
    # Inner face of the fixed finger tip, as the policy knows it (fixed_jaw_x in learning/policies/pick_crate.json).
    tip = robot.find("link[@name='gripper_link']/collision[@name='gripper_3']")
    centre, depth = (float(tip.find(path).get(key).split()[0]) for path, key in (('origin', 'xyz'), ('geometry/box', 'size')))
    assert abs(centre + depth / 2 - -0.0088) < 2e-4
