"""Pure parts of the apple task. The environment itself is exercised by scripts/m17_resets.py."""

import subprocess
import sys

import numpy as np
import torch

from applepic_learning import chassis, so101
from applepic_learning.pick_apple import constants as c


def test_rest_height_on_flat_ground_and_on_a_cap():
    xy = np.array([[0.0, 0.0], [1.0, 1.0]])
    radius = np.array([0.03, 0.045])
    bumps = np.array([[[0.0, 0.0, 0.008]], [[0.0, 0.0, 0.008]]])
    np.testing.assert_allclose(c.rest_height(xy, radius, bumps), [0.038, 0.045])
    # Beside the cap the apple touches both: never lower than on flat ground, continuous between the two.
    line = np.stack([np.linspace(0, 0.2, 400), np.zeros(400)], -1)
    heights = c.rest_height(line, np.full(400, 0.03), np.tile(bumps[:1], (400, 1, 1)))
    assert heights.min() == 0.03 and np.abs(np.diff(heights)).max() < 5e-4


def test_rest_height_is_the_same_with_torch():
    rng = np.random.default_rng(0)
    xy, radius = rng.uniform(-0.1, 0.1, (50, 2)), rng.uniform(0.03, 0.045, 50)
    bumps = np.concatenate([rng.uniform(-0.1, 0.1, (50, 6, 2)), rng.uniform(0, 0.008, (50, 6, 1))], -1)
    with_torch = c.rest_height(*(torch.tensor(v) for v in (xy, radius, bumps)), torch)
    np.testing.assert_allclose(with_torch.numpy(), c.rest_height(xy, radius, bumps))


def test_largest_apple_fits_in_the_basket_and_the_drop_point_is_above_it():
    low, high = np.array(c.BASKET_INNER)
    radius = max(c.DIAMETERS) / 2
    assert ((high - low)[:2] > 2 * radius).all()
    assert low[2] + radius < high[2]                       # a resting apple counts as inside
    drop = np.array(c.DROP_POINT)
    assert (drop[:2] > low[:2] + radius).all() and (drop[:2] < high[:2] - radius).all()
    assert drop[2] - radius > high[2]


def test_stowed_pose_keeps_away_from_the_joint_stops_and_the_robot():
    import warp as wp

    from applepic_learning import reach
    wp.config.quiet = True
    wp.set_device('cpu')
    arm = so101.load_arm()
    stowed = np.array(c.STOWED)
    assert (stowed[:5] > arm.lower[:5] + np.radians(3)).all() and (stowed[:5] < arm.upper[:5] - np.radians(3)).all()
    study = reach.ReachStudy(arm, step_deg=10)
    noise = np.random.default_rng(0).uniform(-c.STOWED_TOLERANCE, c.STOWED_TOLERANCE, (200, 6))
    noise[:, 5] = 0
    position, rotation = arm.forward(stowed + noise)
    for index, link in enumerate(so101.LINKS[2:], start=2):
        points = position[:, None, index] + study.points[link] @ rotation[:, index].swapaxes(-1, -2)
        assert not chassis.inside_boxes(points @ reach.FORWARD.T + np.array(c.ARM_ORIGIN)).any(), link


def test_configuration_loads_before_the_simulator():
    code = '''
import sys
from isaaclab.cli import load_external_tasks
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry
load_external_tasks()
load_cfg_from_registry('ApplePic-Pick-Apple-SO101', 'env_cfg_entry_point')
assert 'pxr' not in sys.modules
'''
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
