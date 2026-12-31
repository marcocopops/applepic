"""The robot must give the policy what it saw in training: compared with a pick recorded in Isaac Lab.

`isaac_pick.npz` is written by `learning/scripts/m21_reference.py`.
"""
import json
import os
import sys

import numpy as np
import pytest

from applepic_skills.kinematics import Arm
from applepic_skills.pick_skill import load, PickSkill

xacro = pytest.importorskip('xacro')

HERE = os.path.dirname(os.path.realpath(__file__))
POLICY = os.path.join(HERE, '..', 'policies', 'pick_crate')
PARTS = {'joint_pos': 6, 'joint_vel': 6, 'joint_target': 6, 'action': 6, 'gripper position': 3, 'gripper quaternion': 4,
         'gripper velocity': 3, 'gripper rotation': 3, 'apple': 3, 'apple from grip': 3, 'apple to drop': 3,
         'radius': 1, 'fold': 5, 'milestones': 3}


@pytest.fixture(scope='module')
def numbers():
    with open(POLICY + '.json') as f:
        return json.load(f)


@pytest.fixture(scope='module')
def arm(numbers):
    robot = os.path.join(HERE, '..', '..', 'applepic_description', 'urdf', 'applepic.urdf.xacro')
    return Arm(xacro.process_file(robot).toxml(), numbers['joints'])


@pytest.fixture(scope='module')
def pick():
    with np.load(os.path.join(HERE, 'isaac_pick.npz')) as data:
        return dict(data)


def started(arm, numbers, pick, policy=None):
    skill = PickSkill(arm, numbers, policy)
    skill.start(pick['apple'][0], pick['radius'][0], pick['joint_pos'][0])
    # The training lets the apples go anywhere in the crate; the recording tells where this one goes (the arm does not turn the frame).
    first = sum(size for name, size in list(PARTS.items())[:list(PARTS).index('apple to drop')])
    skill.drop = pick['apple'][0].astype(float) + pick['obs'][0][first:first + 3]
    return skill


def test_observation_is_the_one_of_the_training(arm, numbers, pick):
    skill = started(arm, numbers, pick)
    worst = {}
    for k in range(len(pick['obs'])):
        skill.apple = pick['apple'][k].astype(float)
        skill.grasped, skill.lifted, skill.in_basket = pick['flags'][k] > 0.5
        skill.joint_target = pick['joint_target'][k].astype(float)
        skill.action = pick['action'][k - 1].astype(float) if k else np.zeros(6)
        error = np.abs(skill.observation(pick['joint_pos'][k].astype(float), pick['joint_vel'][k].astype(float))
                       - pick['obs'][k])
        start = 0
        for name, size in PARTS.items():
            worst[name] = max(worst.get(name, 0.0), error[start:start + size].max())
            start += size
        assert start == error.size == 55
    # Exact but for the 0.1 mm between the two arm models; velocities are 0.001 m/s and 0.01 rad/s.
    limits = {'gripper velocity': 2e-3, 'gripper rotation': 1e-2}
    assert {n: float(e) for n, e in worst.items() if e > limits.get(n, 1e-3)} == {}


def replay(arm, numbers, pick, holding):
    skill = started(arm, numbers, pick, lambda observation: np.zeros(6))
    flags, apples = [], []
    for k in range(len(pick['obs'])):
        skill.decide(pick['joint_pos'][k], pick['joint_vel'][k], holding[k])
        flags.append((skill.grasped, skill.lifted, skill.in_basket))
        apples.append(skill.apple.copy())
    return skill, np.array(flags), np.array(apples)


def test_milestones_and_apple_follow_the_recorded_pick(arm, numbers, pick):
    holding = pick['contacts'].min(1) > 0.5
    skill, flags, apples = replay(arm, numbers, pick, holding)
    first = [np.argmax(f, axis=0) for f in (flags, pick['flags'] > 0.5)]
    assert flags[-1].all() and np.abs(first[0] - first[1]).max() <= 3, first     # within 0.1 s of the training
    assert not skill.failure
    held = slice(first[1][0], first[1][2] - 5)
    assert np.linalg.norm(apples[held] - pick['apple'][held], axis=1).max() < 0.02


def test_dropped_apple_folds_the_arm(arm, numbers, pick):
    holding = pick['contacts'].min(1) > 0.5
    lifted = int(np.argmax(pick['flags'][:, 1])) + 3
    holding[lifted:] = False
    skill, _, _ = replay(arm, numbers, pick, holding)
    assert skill.failure == 'apple dropped' and skill.phase == 'fold'


def test_targets_are_clipped_offsets_from_the_measured_joints(arm, numbers):
    skill = PickSkill(arm, numbers, lambda observation: np.array([5.0, -5.0, 0.5, 0.0, 1.0, -1.0]))
    skill.start([0.3, 0.1, 0.04], 0.04, np.zeros(6))
    skill.decide(np.zeros(6), np.zeros(6), False)
    np.testing.assert_allclose(skill.target(np.ones(6)), 1 + np.array([0.1, -0.08, 0.075, 0.0, 0.1, -0.03]))


def test_every_apple_is_let_go_inside_the_crate(arm, numbers):
    skill = PickSkill(arm, numbers, None)
    for count in range(12):
        skill.start([0.3, 0.1, 0.04], 0.04, np.zeros(6), in_crate=count)
        assert skill._in_crate(skill.drop) and tuple(skill.drop[:2]) == tuple(numbers['drop_order'][min(count, 9)])
        assert 0.02 < skill.drop[2] - 0.04 - skill._crate_floor(skill.drop[0]) < 0.05
    assert not skill._in_crate(np.array([0.12, 0.11, 0.20])) and not skill._in_crate(np.array([0.3, 0.0, 0.2]))   # arm, ground


def test_onnx_policy_gives_the_recorded_actions(pick):
    sys.path.append(os.path.join(HERE, '..', '..', '..', '.python-deps'))
    pytest.importorskip('onnxruntime')
    policy, _ = load(POLICY + '.onnx', POLICY + '.json')
    actions = np.array([policy(observation) for observation in pick['obs']]).clip(-1, 1)
    assert np.abs(actions - pick['action']).max() < 1e-4


def test_lets_go_of_an_apple_stuck_above_the_crate(arm, numbers, pick):
    skill = started(arm, numbers, pick, lambda observation: -np.ones(6))
    x, y = numbers['drop_order'][0]
    skill.start((0.3, 0.1, 0.04), 0.04, pick['joint_pos'][0])
    skill.apple = np.array([x - 0.03, y - 0.02, 0.3])
    skill.lifted = True
    waited = [bool(skill._stuck_above_crate(True)) for _ in range(40)]
    assert not any(waited[:28]) and all(waited[31:])
    assert not skill._stuck_above_crate(False)             # the count starts again once the apple is gone
    skill.apple = np.array([0.4, 0.0, 0.3])
    assert not any(skill._stuck_above_crate(True) for _ in range(60))


def test_jaw_opens_when_it_touches_again_the_apple_let_go(arm, numbers, pick):
    skill = started(arm, numbers, pick, lambda observation: -np.ones(6))
    skill.grasped = skill.lifted = skill.in_basket = True
    jaw = []
    for k in range(20):
        skill.decide(pick['joint_pos'][0], pick['joint_vel'][0], k == 3)
        jaw.append(skill.action[5])
    assert jaw == [-1.0] * 3 + [1.0] * 10 + [-1.0] * 7
