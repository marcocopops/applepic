"""Sanity checks of the robot description (xacro -> URDF), no ROS graph needed."""
import ast
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest

xacro = pytest.importorskip('xacro')

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, '..', 'urdf', 'applepic.urdf.xacro')


@pytest.fixture(scope='module')
def robot():
    return ET.fromstring(xacro.process_file(URDF).toxml())


def _joint_xyz(robot, name):
    joint = robot.find(f"joint[@name='{name}']")
    return [float(v) for v in joint.find('origin').get('xyz').split()]


def test_expected_frames(robot):
    links = {link.get('name') for link in robot.findall('link')}
    assert {'base_footprint', 'base_link', 'left_wheel_link', 'right_wheel_link',
            'caster_link', 'camera_link', 'camera_optical_frame', 'gripper_link', 'gps_link',
            'wrist_camera_link', 'wrist_camera_optical_frame', 'battery_link', 'electronics_link',
            'basket_link', 'arm_base_link', 'moving_jaw_so101_v1_link'} <= links


def _boxes(robot, link):
    """Collision boxes of a link as (name, centre, size)."""
    return [(c.get('name'), [float(v) for v in c.find('origin').get('xyz').split()],
             [float(v) for v in c.find('geometry/box').get('size').split()])
            for c in robot.findall(f"link[@name='{link}']/collision")]


def test_footprint(robot):
    boxes = _boxes(robot, 'base_link')
    assert min(c[0] - s[0] / 2 for _, c, s in boxes) == pytest.approx(-0.44)
    assert max(c[0] + s[0] / 2 for _, c, s in boxes) == pytest.approx(0.18)
    assert max(c[1] + s[1] / 2 for _, c, s in boxes) == pytest.approx(0.315)


def test_mass_is_the_estimate_of_the_layout_study(robot):
    total = sum(float(m.get('value')) for m in robot.findall('link/inertial/mass'))
    assert total == pytest.approx(14.8, abs=0.6)


def test_wheels_touch_ground_on_rotation_axis(robot):
    base_z = _joint_xyz(robot, 'base_joint')[2]
    radius = float(robot.find("link[@name='left_wheel_link']/collision/geometry/cylinder")
                   .get('radius'))
    for side, sign in (('left', 1), ('right', -1)):
        x, y, z = _joint_xyz(robot, f'{side}_wheel_joint')
        assert x == pytest.approx(0.0)
        assert sign * y > 0
        assert base_z + z - radius == pytest.approx(0.0, abs=1e-9)


def test_chassis_clears_apples(robot):
    # Apples are up to 9 cm tall: a lower chassis pushes (and sometimes launches) them.
    base_z = _joint_xyz(robot, 'base_joint')[2]
    assert min(base_z + c[2] - s[2] / 2 for _, c, s in _boxes(robot, 'base_link')) > 0.09 + 0.015


def test_crate_slopes_towards_the_arm(robot):
    """A plain box set nose down: apples roll to the front, the walls keep them in, nothing touches its neighbours."""
    joint = robot.find("joint[@name='basket_joint']/origin")
    front, _, low = (float(v) for v in joint.get('xyz').split())
    tilt = float(joint.get('rpy').split()[1])
    assert np.degrees(tilt) == pytest.approx(5.0)
    floor = _boxes(robot, 'basket_link')[0]
    length = floor[2][0] / 2 - floor[1][0]
    assert front - length * np.cos(tilt) == pytest.approx(-0.235, abs=1e-3)   # just ahead of the cabin
    assert low == pytest.approx(0.15) and front < 0.16                        # on the rails, behind the bumper
    tops = [c[2] + s[2] / 2 - floor[2][2] for _, c, s in _boxes(robot, 'basket_link')[2:]]
    assert max(tops) == pytest.approx(0.10) and min(tops) == pytest.approx(0.07)


def test_crate_matches_the_layout_study(robot):
    """Same boards as TRAY of learning/applepic_learning/prototype.py, where the reach of the arm was computed."""
    study = open(os.path.join(HERE, '..', '..', '..', 'learning', 'applepic_learning', 'prototype.py'), encoding='utf-8').read()
    tray = ast.literal_eval(re.search(r'^TRAY = (\(.*?\)\)\))$', study, re.M | re.S).group(1))
    joint = robot.find("joint[@name='basket_joint']/origin")
    x, _, z = (float(v) for v in joint.get('xyz').split())
    main, step = _boxes(robot, 'basket_link')[:2]
    assert (x, z) == pytest.approx(tray[1:3])
    assert main[2][0] / 2 - main[1][0] == pytest.approx(tray[3])
    assert step[2][0] == pytest.approx(tray[4])
    assert step[1][1] + step[2][1] / 2 == pytest.approx(tray[5])


def test_gz_plugins_present(robot):
    names = {p.get('name') for p in robot.iter('plugin')}
    assert 'gz::sim::systems::DiffDrive' in names
    assert 'gz::sim::systems::OdometryPublisher' in names
    assert 'gz_ros2_control::GazeboSimROS2ControlPlugin' in names
    topics = [s.find('topic').text for s in robot.iter('sensor') if s.get('type') == 'camera']
    assert topics == ['camera/image_raw', 'wrist_camera/image_raw']


def test_bumper_covers_the_wheels_but_not_their_ground_contact(robot):
    sensors = [s.get('name') for s in robot.iter('sensor') if s.get('type') == 'contact']
    assert sensors == ['fixed_contact', 'moving_contact', 'chassis_bumper']
    name, centre, size = _boxes(robot, 'base_link')[0]
    assert name == 'bumper' and size[1] > 0.56 + 0.05
    # A trunk touches it before the wheels and the base of the arm
    guard = next(box for box in _boxes(robot, 'base_link') if box[0] == 'arm_guard')
    assert centre[0] + size[0] / 2 > max(0.125, guard[1][0] + guard[2][0] / 2)


def test_wheels_and_caster_drive_over_the_apples(robot):
    masks = {g.get('reference'): g.find('.//collide_bitmask') for g in robot.findall('gazebo')}
    for link in ('left_wheel_link', 'right_wheel_link', 'caster_link'):
        assert masks[link].text == '0x01'
