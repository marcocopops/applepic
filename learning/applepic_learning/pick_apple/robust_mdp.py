"""Terms of the robust task (M18): observations from imperfect sensors, and costs for a gentler real arm."""

import torch

from isaaclab.managers import ManagerTermBase
from isaaclab.utils.math import quat_apply, quat_apply_inverse, quat_mul

from isaaclab_tutorial.tasks.place_vial.mdp.events import randomize_joint_viscous_friction  # noqa: F401

from . import constants as c
from .estimate import CameraError, SingleLook, believed_gripper
from .mdp import *  # noqa: F401, F403
from .mdp import joint_target, task

ARM_LINKS = ('shoulder', 'upper_arm', 'lower_arm', 'wrist', 'gripper')   # each turned by the joint of the same rank


class Senses:
    """Encoders and camera of each environment: one look at the apple at the start of the episode."""

    def __init__(self, env):
        self.env, self.t = env, task(env)
        n, device = env.num_envs, env.device
        self.encoder_bias = torch.zeros(n, 6, device=device)
        self.apple = SingleLook(n, env.step_dt, device, getattr(env.cfg, 'camera_error', CameraError()), self.t.grip)
        self.links = [self.t.robot.find_bodies(name)[0][0] for name in ARM_LINKS]
        self.last_step = torch.full((n,), -1, device=device)
        self.fresh = torch.ones(n, dtype=torch.bool, device=device)   # episodes without a camera frame yet

    def refresh(self):
        # Several observation terms call this, and the observations are computed twice when an episode ends.
        due = self.fresh | (self.last_step != self.env.common_step_counter)
        if not due.any():
            return
        self.apple.start(self.fresh)
        self.last_step[:] = self.env.common_step_counter
        self.fresh[:] = False
        position, quaternion = self.gripper()
        t = self.t
        fixed, moving = t.contacts()
        self.apple.update(t.apple_position(), ((fixed & moving) | t.grasped) & ~t.in_basket, position, quaternion, due)
        rest = t.release_point.clone()
        rest[:, 2] = c.floor_height(rest[:, 0]) + self.radius()
        self.apple.put(t.in_basket, rest)

    def gripper(self):
        """Gripper pose the robot computes from its encoders, robot frame."""
        data = self.t.robot.data
        origins = data.body_pos_w.torch[:, self.links] - self.env.scene.env_origins[:, None]
        quaternions = data.body_quat_w.torch[:, self.links]
        up = torch.zeros_like(origins)
        up[..., 2] = 1.0
        return believed_gripper(origins[:, -1], quaternions[:, -1], origins, quat_apply(quaternions, up),
                                self.encoder_bias[:, :5])

    def radius(self):
        return self.t.radius + self.apple.radius_error


def senses(env):
    if not hasattr(env, '_applepic_senses'):
        env._applepic_senses = Senses(env)
    return env._applepic_senses


def reset_senses(env, env_ids, bound=0.01):
    """New encoder bias; the next camera frame starts a new estimate."""
    ids = slice(None) if env_ids is None else env_ids
    senses(env).fresh[ids] = True
    bias = senses(env).encoder_bias
    bias[ids] = torch.empty_like(bias[ids]).uniform_(-bound, bound)


def _to_arm(env, vector):
    return quat_apply_inverse(env.scene['robot'].data.root_quat_w.torch, vector)


# Observations, same sizes and order as in the M17 task
def encoder_joint_pos(env):
    return task(env).joint_pos() + senses(env).encoder_bias


def encoder_joint_target(env):
    return joint_target(env) + senses(env).encoder_bias


def believed_gripper_state(env):
    """Like `body_state_b` of the gripper, position and orientation from the encoders."""
    s, robot = senses(env), env.scene['robot']
    position, quaternion = s.gripper()
    root = robot.data.root_quat_w.torch
    inverse = torch.cat((-root[:, :3], root[:, 3:]), dim=-1)
    return torch.cat((
        quat_apply_inverse(root, position - position.new_tensor(c.ARM_ORIGIN)), quat_mul(inverse, quaternion),
        quat_apply_inverse(root, robot.data.body_lin_vel_w.torch[:, s.t.gripper]),
        quat_apply_inverse(root, robot.data.body_ang_vel_w.torch[:, s.t.gripper])), dim=-1)


def measured_apple(env):
    """Where the robot believes the apple is, in the arm frame."""
    s = senses(env)
    s.refresh()
    return _to_arm(env, s.apple.measured - s.apple.measured.new_tensor(c.ARM_ORIGIN))


def averaged_apple_from_grip(env):
    s = senses(env)
    s.refresh()
    position, quaternion = s.gripper()
    grip = s.t.grip.clone()
    grip[:, 0] += s.apple.radius_error
    return quat_apply_inverse(quaternion, s.apple.average(position, quaternion) - position) - grip


def averaged_apple_to_drop(env):
    s = senses(env)
    s.refresh()
    average = s.apple.average(*s.gripper())
    return _to_arm(env, task(env).drop - average)


def believed_radius(env):
    return senses(env).radius()[:, None]


def encoder_fold_offset(env):
    return task(env).stowed_pose[:5] - encoder_joint_pos(env)[:, :5]


# Costs
def box_distance(points, boxes):
    """From points (n, k, 3) to the nearest of the boxes (m, 2, 3), 0 inside."""
    outside = (boxes[:, 0] - points[:, :, None]).clamp_min(0) + (points[:, :, None] - boxes[:, 1]).clamp_min(0)
    return torch.linalg.vector_norm(outside, dim=-1).amin(-1)


class near_camera(ManagerTermBase):
    """From 0 when the arm and the held apple are `margin` away from the head and the boom of its camera, to 1 at contact."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.boxes = torch.tensor([c.HEAD, c.BOOM], device=env.device)

    def __call__(self, env, margin=0.04):
        t = task(env)
        gap = box_distance(t.apple_position()[:, None], self.boxes)[:, 0] - t.radius
        if t.resets is not None:
            position = t.robot.data.body_pos_w.torch[:, t.links] - env.scene.env_origins[:, None]
            quaternion = t.robot.data.body_quat_w.torch[:, t.links]
            count = t.link_points.shape[1]
            points = position[:, :, None] + quat_apply(
                quaternion[:, :, None].expand(-1, -1, count, -1).contiguous(),
                t.link_points[None].expand(len(position), -1, -1, -1).contiguous())
            gap = torch.minimum(gap, box_distance(points.flatten(1, 2), self.boxes).amin(1))
        return (1 - gap / margin).clamp(0.0, 1.0)


def motor_effort(env):
    """Sum over the joints of (torque / stall torque) squared: what heats the servos."""
    data, joints = env.scene['robot'].data, task(env).joints
    torque = (data.joint_stiffness.torch[:, joints] * (joint_target(env) - task(env).joint_pos())
              - data.joint_damping.torch[:, joints] * data.joint_vel.torch[:, joints])
    return (torque / c.EFFORT_LIMIT).clamp(-1.0, 1.0).square().sum(-1)


__all__ = [name for name in dir() if not name.startswith('_')]
