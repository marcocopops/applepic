"""The realistic world without its images (no GPU). Needs ROS for xacro."""
from dataclasses import replace

import numpy as np
import pytest

from applepic_newton.physics import World
from applepic_newton.scene import grass_part, Ground, GRASS_DENSITY
from applepic_newton.urdf import expand, Robot
from one_tree import scene, START


@pytest.fixture(scope='module')
def robot(tmp_path_factory):
    return Robot.read(expand(tmp_path_factory.mktemp('urdf') / 'applepic.urdf'))


def test_places_of_the_robot(robot):
    body, offset = robot.place['camera_optical_frame']
    assert body == 'base_footprint'
    np.testing.assert_allclose(offset[:3, 3], (-0.095, 0, 0.65), atol=1e-6)
    np.testing.assert_allclose(offset[:3, 2], (np.cos(0.4887), 0, -np.sin(0.4887)), atol=1e-6)      # looks ahead and down
    assert robot.place['wrist_camera_optical_frame'][0] == 'gripper_link'
    assert set(robot.stowed) == {'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'}


def test_drives_over_uneven_ground(robot):
    config, apples = scene()
    world = World(robot, config, apples, Ground(1), START)
    world.step(480)
    before = world.poses()['base_footprint']
    world.drive(0.2, 0.0)
    world.step(960)
    after = world.poses()['base_footprint']
    assert 0.35 < np.linalg.norm(after[:2, 3] - before[:2, 3]) < 0.41
    assert after[2, 2] > np.cos(np.radians(8))
    assert np.abs(world.joints() - list(robot.stowed.values())).max() < 0.05
    ground = Ground(1)
    for apple in apples:
        x, y, z = world.poses()[apple.name][:3, 3]
        assert 0.35 * apple.shape.height < z - ground.height(x, y) < 0.6 * apple.shape.diameter


def test_nothing_creeps_and_contacts_have_names(robot):
    config, apples = scene()
    world = World(robot, config, apples, Ground(1), START)
    world.step(480)
    before = world.poses()
    world.step(480)
    after = world.poses()
    assert max(np.linalg.norm(after[name][:3, 3] - before[name][:3, 3]) for name in ('base_footprint', *(a.name for a in apples))) < 2e-4
    contacts = world.contacts()
    assert {'left_wheel_link', 'right_wheel_link', 'base_footprint', *(a.name for a in apples)} == {a if b == 'ground' else b for a, b, _, _ in contacts}
    weight = sum(force for a, b, force, _ in contacts if 'apple' not in a + b)
    assert abs(weight / 9.81 - float(world.model.body_mass.numpy()[:9].sum())) < 0.5
    assert world.held(contacts) is None


def test_apple_stops_as_computed(robot):
    """Pushed at 0.5 m/s on flat ground: a ball stops after v^2 / 2 / (coefficient g / (7/5 r))."""
    config, apples = scene()
    apple = replace(apples[0], shape=replace(apples[0].shape, spheres=((0.0, 0.0, 0.0, 0.0375),), diameter=0.075, height=0.075))
    world = World(robot, config, [apple], Ground(1, waves=()), (2.0, 2.0, 0.0))
    world.place(apple.name, (2.0, 5.0, 0.0375))
    world.step(100)
    speeds, d = world.state.joint_qd.numpy(), world.dof[apple.name]
    speeds[d:d + 6] = 0.5, 0, 0, 0, 0.5 / 0.0375, 0
    world.state.joint_qd.assign(speeds)
    world.step(960)
    x, y, _ = world.poses()[apple.name][:3, 3]
    inertia = 1 + apple.shape.inertia[0] / apple.shape.mass / 0.0375**2
    np.testing.assert_allclose((x - 2.0, y), (0.5**2 / 2 * inertia * 0.0375 / (0.004 * 9.81), 5.0), atol=0.01)


def test_no_grass_through_the_apples(tmp_path):
    config, apples = scene()
    part = grass_part(Ground(1), config['trees'][0], 1.0, config, apples, tmp_path)
    feet = part.vertices.reshape(-1, 5, 3)[:, :2].mean(axis=1)
    assert 0.9 * GRASS_DENSITY < len(feet) / 4.0 < 1.02 * GRASS_DENSITY
    assert min(np.hypot(*(feet[:, :2] - (a.x, a.y)).T).min() / a.shape.diameter for a in apples) > 0.34
