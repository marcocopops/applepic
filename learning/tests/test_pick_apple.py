"""Pure parts of the apple task. The environment itself is exercised by scripts/r2_resets.py."""

import subprocess
import sys

import numpy as np
import torch

from applepic_learning import layout, prototype, so101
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


def test_drop_points_are_free_and_inside_the_crate():
    for seed in (0, 1):
        for size, diameter in enumerate(c.DIAMETERS):
            for pile in range(c.PILE_COUNT):
                others, drop = c.filling(seed, size, pile)
                inside = others[others[:, 2] > 0]
                assert len(inside) == pile % 10
                assert c.in_crate(inside[:, :3] * (1, 1, 0) + (0, 0, 0.22)).all()      # a few lie on top of the others
                resting = drop - (0, 0, prototype.DROP_GAP)
                assert c.in_crate(resting) and drop[2] - diameter / 2 - c.floor_height(drop[0]) < c.GENTLE_GAP
                if len(inside):       # at worst it touches one of them when the crate is full
                    gap = np.linalg.norm(inside[:, :3] - drop, axis=1) - (inside[:, 3] + diameter) / 2
                    assert gap.min() > (0.02 if len(inside) < 7 else -0.02), (seed, size, pile)


def test_in_crate_is_the_same_with_torch_and_knows_the_notch():
    points = np.random.default_rng(0).uniform((-0.3, -0.3, 0.1), (0.2, 0.3, 0.35), (2000, 3))
    np.testing.assert_array_equal(c.in_crate(points), c.in_crate(torch.tensor(points), torch).numpy())
    assert not c.in_crate(np.array([0.12, 0.11, 0.21]))          # the arm
    assert not c.in_crate(np.array([0.30, 0.0, 0.05])) and c.in_crate(np.array([-0.10, 0.0, 0.22]))


def _study():
    import warp as wp

    from applepic_learning import reach
    wp.config.quiet = True
    wp.set_device('cpu')
    return reach.ReachStudy(so101.load_arm(), step_deg=10)


def test_arm_origin_puts_the_pan_axis_in_its_place():
    arm = so101.load_arm()
    pan = np.array(c.ARM_ORIGIN) + arm.joint_position[0]
    np.testing.assert_allclose(pan[:2], prototype.CHOSEN.arm[:2], atol=1e-5)
    assert np.isclose(c.ARM_ORIGIN[2] + so101.BASE_BOTTOM_Z, prototype.CHOSEN.arm[2])


def test_stowed_pose_keeps_away_from_the_joint_stops_the_robot_and_the_apples():
    study = _study()
    arm, stowed = study.arm, np.array(c.STOWED)
    assert (stowed[:5] > arm.lower[:5] + np.radians(3)).all() and (stowed[:5] < arm.upper[:5] - np.radians(3)).all()
    cell = layout.Cell(study, prototype.CHOSEN)
    for crate in (*prototype.PILES, *prototype.TRAINING_PILES):
        assert not cell.collides(stowed[None], 0.09, crate, holding=False, margin=0.01).any()
    noise = np.random.default_rng(0).uniform(-c.STOWED_TOLERANCE, c.STOWED_TOLERANCE, (200, 6))
    noise[:, 5] = 0
    assert cell.collides(stowed + noise, 0.09, prototype.PILES[0], holding=False).mean() < 0.01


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
