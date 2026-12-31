"""Simulated camera and encoders of the robust task (M18)."""

import numpy as np
import torch

from applepic_learning import so101
from applepic_learning.pick_apple.estimate import AppleEstimate, CameraError, SingleLook, believed_gripper

STEP = 1 / 30
IDENTITY = torch.tensor([[0.0, 0.0, 0.0, 1.0]])


def run(estimate, positions, held=False, gripper=None):
    n = len(estimate.bias)
    measured, average = [], []
    for index, position in enumerate(positions):
        place = torch.zeros(n, 3) if gripper is None else gripper[index].expand(n, 3)
        estimate.update(position.expand(n, 3), torch.full((n,), held), place, IDENTITY.expand(n, 4))
        measured.append(estimate.measured.clone())
        average.append(estimate.average(place, IDENTITY.expand(n, 4)).clone())
    return torch.stack(measured), torch.stack(average)


def test_error_sizes_are_those_of_the_brief():
    torch.manual_seed(0)
    n = 4000
    estimate = AppleEstimate(n, STEP, 'cpu', CameraError(dropout_rate=0.0))
    estimate.start(torch.ones(n, dtype=torch.bool))
    length = torch.linalg.vector_norm(estimate.bias, dim=-1)
    assert length.max() <= 0.020 and length.mean() > 0.009
    truth = torch.tensor([0.6, 0.2, 0.04])
    measured, average = run(estimate, [truth] * 40)
    noise = measured - truth - estimate.bias
    assert abs(noise.std().item() - 0.015) < 2e-4 and noise.mean().abs() < 2e-4
    assert (average[-1] - truth - estimate.bias).std() < 0.015 / 4   # averaging helps, the bias stays


def test_measurement_is_frozen_during_dropouts():
    torch.manual_seed(1)
    n = 500
    estimate = AppleEstimate(n, STEP, 'cpu', CameraError(dropout_rate=0.5))
    estimate.start(torch.ones(n, dtype=torch.bool))
    measured, _ = run(estimate, [torch.zeros(3)] * 300)
    frozen = (measured[1:] == measured[:-1]).all(-1)
    share = frozen.float().mean().item()           # one dropout of 0.3 s every 2 s or so
    assert 0.08 < share < 0.20
    longest = max(len(run_) for column in frozen.T for run_ in ''.join('x' if v else ' ' for v in column).split())
    assert longest * STEP < 2 * 0.5 + 0.1


def test_average_follows_the_gripper_once_the_apple_is_held():
    n = 3
    estimate = AppleEstimate(n, STEP, 'cpu', CameraError(noise=0.0, bias=0.0, dropout_rate=0.0))
    estimate.start(torch.ones(n, dtype=torch.bool))
    run(estimate, [torch.tensor([0.6, 0.2, 0.04])] * 10)
    path = [torch.tensor([0.6, 0.2, 0.14 + 0.02 * i]) for i in range(20)]     # 0.6 m/s
    _, average = run(estimate, [p - torch.tensor([0.0, 0.0, 0.10]) for p in path], held=True, gripper=path)
    truth = torch.stack(path) - torch.tensor([0.0, 0.0, 0.10])
    np.testing.assert_allclose(average[:, 0].numpy(), truth.numpy(), atol=1e-6)


def test_start_only_touches_the_new_episodes():
    estimate = AppleEstimate(4, STEP, 'cpu')
    estimate.start(torch.ones(4, dtype=torch.bool))
    run(estimate, [torch.zeros(3)] * 5)
    bias, mean = estimate.bias.clone(), estimate.mean.clone()
    estimate.start(torch.tensor([True, False, False, False]))
    assert (estimate.bias[1:] == bias[1:]).all() and (estimate.mean[1:] == mean[1:]).all()
    assert estimate.count.tolist() == [0, 5, 5, 5] and (estimate.bias[0] != bias[0]).any()


def test_believed_gripper_is_the_kinematics_of_the_encoder_angles():
    import warp as wp
    wp.config.quiet = True
    wp.set_device('cpu')
    arm = so101.load_arm()
    rng = np.random.default_rng(0)
    q = rng.uniform(arm.lower * 0.9, arm.upper * 0.9, (50, 6))
    bias = np.concatenate([rng.uniform(-0.01, 0.01, (50, 5)), np.zeros((50, 1))], axis=1)
    position, rotation = arm.forward(q)
    wanted_position, wanted_rotation = (value[:, 5] for value in arm.forward(q + bias))

    def tensor(value):
        return torch.tensor(np.array(value), dtype=torch.float64)

    from isaaclab.utils.math import matrix_from_quat, quat_from_matrix
    got_position, got_quaternion = believed_gripper(
        tensor(position[:, 5]), quat_from_matrix(tensor(rotation[:, 5])), tensor(position[:, 1:6]),
        tensor(rotation[:, 1:6, :, 2]), tensor(bias[:, :5]))
    assert np.abs(got_position.numpy() - wanted_position).max() < 3e-4              # against up to 5 mm of error
    assert np.abs(wanted_position - position[:, 5]).max() > 2e-3
    assert np.abs(matrix_from_quat(got_quaternion).numpy() - wanted_rotation).max() < 2e-3


def test_only_due_environments_get_a_camera_frame():
    estimate = AppleEstimate(2, STEP, 'cpu')
    estimate.start(torch.ones(2, dtype=torch.bool))
    place, turn = torch.zeros(2, 3), IDENTITY.expand(2, 4)
    estimate.blind[:] = 0.4
    before = {k: getattr(estimate, k)[1].clone() for k in ('mean', 'measured', 'count', 'blind', 'held')}
    estimate.update(torch.ones(2, 3), torch.ones(2, dtype=torch.bool), place, turn, torch.tensor([True, False]))
    assert all((getattr(estimate, k)[1] == v).all() for k, v in before.items())
    assert estimate.blind[0] < 0.4 and estimate.held[0]


def test_single_look_follows_the_gripper_and_not_the_pushed_apple():
    n, still = 3, torch.tensor([[0.0, 0.0, 0.0, 1.0]]).repeat(3, 1)
    grip = torch.tensor([[0.03, 0.0, -0.10]]).repeat(n, 1)
    estimate = SingleLook(n, STEP, 'cpu', CameraError(noise=0.0, bias=0.0, diameter=0.0), grip)
    estimate.start(torch.ones(n, dtype=torch.bool))
    apple, hand, no, yes = torch.tensor([[0.3, 0.1, 0.04]]).repeat(n, 1), torch.zeros(n, 3), torch.zeros(n, dtype=bool), torch.ones(n, dtype=bool)
    hand[:] = torch.tensor([0.28, 0.13, 0.14])
    estimate.update(apple, no, hand, still)
    estimate.update(apple + 0.02, no, hand, still)                    # pushed: the robot does not know
    assert torch.allclose(estimate.measured, apple)
    estimate.update(apple, yes, hand, still)
    assert torch.allclose(estimate.measured, hand + grip + torch.tensor([0.0, -0.015, 0.0]))     # not further along the fingers
    estimate.update(apple, yes, hand + 0.1, still)
    assert torch.allclose(estimate.measured, hand + 0.1 + grip + torch.tensor([0.0, -0.015, 0.0]))
    estimate.update(apple, no, hand + 0.1, still)
    left = estimate.measured.clone()
    estimate.update(apple, no, hand, still)
    assert torch.allclose(estimate.measured, left)                    # stays where it was let go
    estimate.put(torch.tensor([True, False, False]), apple)
    assert torch.allclose(estimate.measured[0], apple[0]) and torch.allclose(estimate.measured[1:], left[1:])
