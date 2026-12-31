"""Pictures of the crate drawn with flat colours: wood, foam, red spheres. The real pictures are in sim_newton/scripts/crate_scenes.py."""
import json
import os

import cv2
import numpy as np
import pytest

from applepic_skills.crate_view import Crate, find_apples, joint_errors, Scene, SQUASHED, View
from applepic_skills.kinematics import Arm, quat_matrix

xacro = pytest.importorskip('xacro')
HERE = os.path.dirname(__file__)
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
K = (415.3, 415.3, 320.0, 240.0)
WOOD, FOAM, APPLE = (50, 85, 120), (80, 65, 55), (40, 40, 200)


@pytest.fixture(scope='module')
def robot():
    urdf = xacro.process_file(os.path.join(HERE, '..', '..', 'applepic_description', 'urdf', 'applepic.urdf.xacro')).toxml()
    arm = Arm(urdf, JOINTS, tip='wrist_camera_optical_frame')

    def camera(q):
        out = np.eye(4)
        out[:3, 3], turn = arm.gripper(q)
        out[:3, :3] = quat_matrix(turn)
        return out
    with open(os.path.join(HERE, '..', 'config', 'crate_look.json'), encoding='utf-8') as f:
        return Crate(urdf), camera, [np.array(q) for q in json.load(f)['poses']]


def picture(crate, camera, spheres):
    view = View(crate, np.zeros((960, 1280, 3), np.uint8), camera, [2 * v for v in K])        # drawn at full size: View halves it
    u, v = np.meshgrid(np.arange(640) + 0.5, np.arange(480) + 0.5)
    rays = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones_like(u)], -1)
    rays = rays / np.linalg.norm(rays, axis=-1, keepdims=True) @ view.turn.T
    hit = view.origin + np.where(np.isfinite(view.boards), view.boards, 0)[..., None] * rays
    image = np.full((480, 640, 3), (90, 160, 70), np.uint8)
    boards = np.isfinite(view.boards)
    image[boards] = FOAM
    image[boards & (hit[..., 2] < crate.floor + 0.001)] = WOOD
    best = np.where(boards, view.boards, np.inf)
    for sphere in sorted(spheres, key=lambda s: -np.linalg.norm(s[:3] - view.origin)):
        to = sphere[:3] - view.origin
        along = rays @ to
        inside = (to @ to - along**2 < sphere[3]**2) & (along - sphere[3] < best)
        light = 0.6 + 0.4 * np.sqrt(np.clip(1 - (to @ to - along**2) / sphere[3]**2, 0, 1))
        image[inside] = (np.array(APPLE) * light[..., None])[inside]
    return cv2.GaussianBlur(image, (3, 3), 0)


def on_floor(crate, *apples):
    return np.array([[x, y, crate.floor + SQUASHED * r, r] for x, y, r in apples])


def test_crate_of_the_urdf(robot):
    crate = robot[0]
    assert crate.floor == pytest.approx(0.010)
    assert crate.high - crate.low == pytest.approx([0.3865, 0.50, 0.11], abs=0.003)          # a board across a corner sticks out by 2 mm
    assert crate.above_floor(-0.2, 0.1) and not crate.above_floor(-0.02, 0.2)          # the arm stands there


def test_apples_that_touch(robot):
    crate, camera, looks = robot
    true = on_floor(crate, (-0.15, -0.02, 0.043), (-0.15, 0.056, 0.032), (-0.22, 0.01, 0.036), (-0.25, -0.18, 0.030))
    found, _ = find_apples(crate, [(picture(crate, camera(q), true), camera(q)) for q in looks], K)
    places = (found[:, :3] - crate.pose[:3, 3]) @ crate.pose[:3, :3]
    assert len(found) == 4
    for t in true:
        k = int(np.linalg.norm(places - t[:3], axis=1).argmin())
        assert np.linalg.norm(places[k] - t[:3]) < 0.01
        assert abs(found[k, 3] - t[3]) < 0.004


def test_empty_crate(robot):
    crate, camera, looks = robot
    found, gains = find_apples(crate, [(picture(crate, camera(q), []), camera(q)) for q in looks], K)
    assert len(found) == len(gains) == 0


def test_joints_corrected_on_the_boards(robot):
    """What matters is where the camera is believed to be: the errors of two joints can cancel each other."""
    crate, camera, looks = robot
    bias = np.array([0.01, -0.01, 0.01, 0.01, -0.01, 0.0])
    pictures, read = [picture(crate, camera(q), []) for q in looks], [q - bias for q in looks]
    more = joint_errors(crate, pictures, read, camera, K)
    spot = np.append(crate.pose[:3, 3] + [-0.15, 0.0, 0.05], 1.0)

    def off(added):
        return np.mean([np.linalg.norm((np.linalg.inv(camera(r + added)) - np.linalg.inv(camera(q))) @ spot) for r, q in zip(read, looks)])
    assert off(more) < 0.5 * off(0 * bias)


def test_sphere_behind_a_board_is_not_drawn(robot):
    crate, camera, looks = robot
    view = View(crate, np.zeros((480, 640, 3), np.uint8), camera(looks[0]), K)
    below = np.array([[-0.2, 0.0, -0.10, 0.03]])
    (one,), = Scene(crate, [view]).draw(below)
    assert one is None or not one[2].any()
