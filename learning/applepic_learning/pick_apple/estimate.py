"""What the robot believes instead of what is true: apple position from a camera, joint angles from encoders (M18).

Camera error on the apple centre, on each axis: noise at every measurement, a bias for the whole episode, and dropouts
during which the last measurement repeats. The robot averages the measurements: in its own frame while the apple lies
on the ground, in the gripper frame once it is held.
"""

from dataclasses import dataclass

import torch

from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_from_angle_axis, quat_mul


@dataclass(frozen=True)
class CameraError:
    noise: float = 0.015                 # m, standard deviation
    bias: float = 0.020                  # m, largest length
    dropout_rate: float = 0.5            # per second
    dropout_time: tuple = (0.1, 0.5)     # s
    diameter: float = 0.006              # m, largest error on the apple size
    window: int = 10                     # measurements in the running average


class AppleEstimate:
    """Measured and averaged apple position of each environment, robot frame."""

    def __init__(self, num_envs, step, device, error=CameraError()):
        self.error, self.step, self.device = error, step, device
        self.bias = torch.zeros(num_envs, 3, device=device)
        self.radius_error = torch.zeros(num_envs, device=device)
        self.measured = torch.zeros(num_envs, 3, device=device)
        self.mean = torch.zeros(num_envs, 3, device=device)       # in the frame given by `held`
        self.held = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self.count = torch.zeros(num_envs, device=device)
        self.blind = torch.zeros(num_envs, device=device)         # s left without a measurement

    def start(self, fresh):
        """New episode for the environments of the mask `fresh`."""
        n = len(fresh)
        direction = torch.nn.functional.normalize(torch.randn(n, 3, device=self.device), dim=-1)
        bias = direction * torch.rand(n, 1, device=self.device) * self.error.bias
        radius = (torch.rand(n, device=self.device) - 0.5) * self.error.diameter
        self.bias = torch.where(fresh[:, None], bias, self.bias)
        self.radius_error = torch.where(fresh, radius, self.radius_error)
        self.held = self.held & ~fresh
        self.count = torch.where(fresh, 0.0, self.count)
        self.blind = torch.where(fresh, 0.0, self.blind)

    def update(self, position, held, gripper_position, gripper_quaternion, due=None):
        """One camera frame, for the environments of the mask `due` (all by default).

        `held`: the robot knows that the apple is in its gripper.
        """
        error, n = self.error, len(position)
        due = torch.ones_like(self.held) if due is None else due
        held = torch.where(due, held, self.held)
        # The average changes frame when the apple is gripped.
        in_robot = gripper_position + quat_apply(gripper_quaternion, self.mean)
        in_gripper = quat_apply_inverse(gripper_quaternion, self.mean - gripper_position)
        changed = held & ~self.held
        lost = self.held & ~held
        self.mean = torch.where(changed[:, None], in_gripper, torch.where(lost[:, None], in_robot, self.mean))
        self.held = held.clone()

        self.blind = torch.where(due, (self.blind - self.step).clamp_min(0.0), self.blind)
        starts = due & (self.blind <= 0) & (self.count > 0) & (
            torch.rand(n, device=self.device) < error.dropout_rate * self.step)
        low, high = error.dropout_time
        self.blind = torch.where(starts, low + (high - low) * torch.rand(n, device=self.device), self.blind)
        seen = due & (self.blind <= 0)
        new = position + self.bias + error.noise * torch.randn(n, 3, device=self.device)
        self.measured = torch.where(seen[:, None], new, self.measured)
        self.count = self.count + seen
        weight = (1.0 / self.count.clamp(1, error.window))[:, None]
        local = torch.where(held[:, None], quat_apply_inverse(gripper_quaternion, new - gripper_position), new)
        self.mean = torch.where(seen[:, None], self.mean + weight * (local - self.mean), self.mean)

    def average(self, gripper_position, gripper_quaternion):
        return torch.where(self.held[:, None], gripper_position + quat_apply(gripper_quaternion, self.mean), self.mean)


class SingleLook(AppleEstimate):
    """The apple is measured once, before the arm goes down (R3): nothing corrects the estimate if a finger pushes it.

    Same rule as `PickSkill._follow_apple` on the robot: between the fingers, the apple is centred across them, and at most `ALONG`
    away from the middle of the pads.
    """

    ALONG = 0.015                        # m

    def __init__(self, num_envs, step, device, error, grip):
        super().__init__(num_envs, step, device, error)
        self.grip = grip                 # centre of an apple well placed between the fingers, gripper frame

    def update(self, position, held, gripper_position, gripper_quaternion, due=None):
        due = torch.ones_like(self.held) if due is None else due
        first = due & (self.count == 0)
        seen = position + self.bias + self.error.noise * torch.randn_like(position)
        self.mean = torch.where(first[:, None], seen, self.mean)
        self.held = self.held & ~first
        self.count = torch.where(first, 1.0, self.count)
        held = torch.where(due, held, self.held)
        grip = self.grip.clone()
        grip[:, 0] += self.radius_error
        offset = quat_apply_inverse(gripper_quaternion, self.mean - gripper_position) - grip
        offset[:, 0] = 0.0
        gripped = grip + offset.clamp(-self.ALONG, self.ALONG)
        let_go = gripper_position + quat_apply(gripper_quaternion, self.mean)
        self.mean = torch.where((held & ~self.held)[:, None], gripped,
                                torch.where((self.held & ~held)[:, None], let_go, self.mean))
        self.held = held.clone()
        self.measured = self.average(gripper_position, gripper_quaternion)

    def put(self, where, place):
        """The robot knows where these apples are: in its crate."""
        self.mean = torch.where((where & ~self.held)[:, None], place, self.mean)
        self.measured = torch.where((where & ~self.held)[:, None], place, self.measured)


def believed_gripper(position, quaternion, joint_origins, joint_axes, encoder_bias):
    """Gripper pose computed from joint angles that are off by `encoder_bias` (n, joints), to first order.

    `joint_origins` and `joint_axes` (n, joints, 3) are the true places and directions of the joints that move it.
    """
    turn = joint_axes * encoder_bias[..., None]
    shift = torch.linalg.cross(turn, position[:, None] - joint_origins).sum(1)
    rotation = turn.sum(1)
    angle = torch.linalg.vector_norm(rotation, dim=-1)
    axis = torch.where(angle[:, None] > 1e-9, rotation / angle.clamp_min(1e-9)[:, None],
                       rotation.new_tensor((0.0, 0.0, 1.0)))
    return position + shift, quat_mul(quat_from_angle_axis(angle, axis), quaternion)
