"""Observations, rewards, resets and terminations of the apple task.

One episode: reach the apple, grasp it, lift it, carry it over the crate, release it where there is room, fold the arm. `task(env)`
holds the measurements and the milestones; the `success` termination updates it once per step, before the rewards.
"""

import math

import torch

from isaaclab.envs.mdp import *  # noqa: F401, F403
from isaaclab.managers import ManagerTermBase
from isaaclab.utils.math import quat_apply, quat_apply_inverse

from isaaclab_tasks.core.lift.mdp import abnormal_robot_state, body_state_b  # noqa: F401

from .. import reach, so101
from . import constants as c
from .world import variation_tensors

GRASP_STEPS, STABLE_STEPS = 2, 10


class Task:
    """Measurements shared by all terms, in the robot frame of each environment (origin on the ground)."""

    def __init__(self, env):
        self.env = env
        self.robot, self.apple = env.scene['robot'], env.scene['apple']
        self.joints = self.robot.find_joints(list(so101.JOINTS), preserve_order=True)[0]
        self.gripper = self.robot.find_bodies('gripper')[0][0]
        self.radius = variation_tensors(env)['radius']
        variation = variation_tensors(env)
        self.bumps, self.drop, self.others = variation['bumps'], variation['drop'], variation['others']
        self.combination = variation['size'] * c.PILE_COUNT + variation['pile']
        n, device = env.num_envs, env.device
        self.stowed_pose = torch.tensor(c.STOWED, device=device)
        self.grip = torch.stack((so101.FIXED_JAW_X + self.radius, torch.zeros_like(self.radius),
                                 torch.full_like(self.radius, -reach.GRIP_DEPTH)), dim=-1)
        self.resets = torch.load(c.RESETS, map_location=device, weights_only=True) if c.RESETS.exists() else None
        if self.resets is not None:
            self.links = [self.robot.find_bodies(name)[0][0] for name in self.resets['link_names']]
            self.link_points = self.resets['link_points']          # (links, points, 3)
            # (boxes, 3), (boxes, 3, 3), (boxes, 3): middle, rotation to the robot frame, half size (thick parts a little smaller)
            self.boxes = self.resets['box_middle'], self.resets['box_turn'], self.resets['box_half']
            self.box_applies = self.resets['box_applies']          # (links, boxes)
            self.no_collider = [i for i, name in enumerate(self.resets['point_names']) if name not in ('gripper', 'moving_jaw_so101_v1')]
        for name in ('grasped', 'lifted', 'in_basket', 'success', 'hit'):
            setattr(self, name, torch.zeros(n, dtype=torch.bool, device=device))
        self.grasp_count = torch.zeros(n, dtype=torch.long, device=device)
        self.stable_count = torch.zeros_like(self.grasp_count)
        self.release_point = self.drop.clone()                     # last place of the apple with both jaws on it
        self.phase = torch.zeros_like(self.grasp_count)            # reset phase of the current episode

    # Measurements
    def joint_pos(self):
        return self.robot.data.joint_pos.torch[:, self.joints]

    def apple_position(self):
        return self.apple.data.root_pos_w.torch - self.env.scene.env_origins

    def grip_position(self):
        """Where the centre of this apple is when well placed between the jaws."""
        position = self.robot.data.body_pos_w.torch[:, self.gripper] - self.env.scene.env_origins
        return position + quat_apply(self.robot.data.body_quat_w.torch[:, self.gripper], self.grip)

    def contacts(self):
        def touches(name):
            forces = self.env.scene.sensors[name].data.force_matrix_w.torch
            return torch.linalg.vector_norm(forces, dim=-1).reshape(self.env.num_envs, -1).amax(-1) > 0.05
        return touches('fixed_jaw_contact'), touches('moving_jaw_contact')

    def release_gap(self):
        """Between the floor of the crate and the bottom of the apple when a jaw last let it go."""
        return self.release_point[:, 2] - self.radius - c.floor_height(self.release_point[:, 0])

    def release_error(self):
        """Horizontal distance between the place where the apple was let go and the drop point."""
        return torch.linalg.vector_norm(self.release_point[:, :2] - self.drop[:, :2], dim=-1)

    def well_placed(self):
        """1 for an apple let go at the drop point, about 0.7 at 5 cm, 0 at 40 cm. Without it (R2), the policy let the apples go anywhere."""
        error = self.release_error()
        return 0.5 * (1 - error / 0.40).clamp_min(0.0) + 0.5 * torch.exp(-error / 0.05)

    def fold_error(self):
        return (self.joint_pos()[:, :5] - self.stowed_pose[:5]).abs()

    def apple_in_basket(self):
        return c.in_crate(self.apple_position(), torch)

    def arm_hits_robot(self, depth=0.005):
        """Whether a point of the arm is inside the robot, an apple of the crate or the ground.

        Only the gripper and the jaw have colliders, so the other links would pass through.
        """
        if self.resets is None:
            return torch.zeros_like(self.hit)
        position = self.robot.data.body_pos_w.torch[:, self.links] - self.env.scene.env_origins[:, None]
        quaternion = self.robot.data.body_quat_w.torch[:, self.links]
        count = self.link_points.shape[1]
        points = position[:, :, None] + quat_apply(
            quaternion[:, :, None].expand(-1, -1, count, -1).contiguous(),
            self.link_points[None].expand(len(position), -1, -1, -1).contiguous())
        middle, turn, half = self.boxes
        # Same as turn^T (point - middle), box by box, without a huge temporary tensor.
        local = torch.einsum('nlpi,bij->nlpbj', points, turn) - torch.einsum('bi,bij->bj', middle, turn)
        inside = (local.abs() < half).all(-1).any(2)
        hit = (inside & self.box_applies).any(-1).any(-1) | (points[..., 2] < -depth).any(-1).any(-1)
        # The gripper and the jaw really collide with the other apples.
        free = points[:, self.no_collider].flatten(1, 2)
        gap = torch.cdist(free, self.others[..., :3]) - self.others[:, None, :, 3] / 2
        return hit | (gap < -2 * depth).any(-1).any(-1)

    # Milestones
    def update(self):
        fixed, moving = self.contacts()
        position = self.apple_position()
        off_ground = position[:, 2] > c.rest_height(position[:, :2], self.radius, self.bumps, torch) + 0.006
        self.grasp_count = torch.where(fixed & moving & off_ground, self.grasp_count + 1, 0)
        self.grasped |= self.grasp_count >= GRASP_STEPS
        self.lifted |= self.grasped & (position[:, 2] > c.LIFTED_HEIGHT)
        free = ~(fixed | moving)
        held = (fixed & moving & ~self.in_basket)[:, None]
        self.release_point = torch.where(held, position, self.release_point)
        self.in_basket |= self.apple_in_basket() & free
        done = self.apple_in_basket() & free & (self.fold_error() < c.STOWED_TOLERANCE).all(-1)
        self.stable_count = torch.where(done, self.stable_count + 1, 0)
        self.success = self.stable_count >= STABLE_STEPS
        self.hit = self.arm_hits_robot()

    def flags(self):
        return torch.stack((self.grasped, self.lifted, self.in_basket), dim=-1)

    def restore(self, ids, phase):
        """Milestones an episode starts with, from the phase of its reset pose."""
        self.phase[ids] = phase
        self.grasped[ids] = phase >= c.PHASES.index('lift')
        self.lifted[ids] = phase >= c.PHASES.index('carry')
        self.in_basket[ids] = phase >= c.PHASES.index('fold')
        self.grasp_count[ids] = self.stable_count[ids] = 0
        self.success[ids] = self.hit[ids] = False
        self.release_point[ids] = self.drop[ids]


def task(env):
    if not hasattr(env, '_applepic_task'):
        env._applepic_task = Task(env)
    return env._applepic_task


# Observations
def _to_arm(env, vector):
    return quat_apply_inverse(env.scene['robot'].data.root_quat_w.torch, vector)


def joint_target(env):
    return env.scene['robot'].data.joint_pos_target.torch[:, task(env).joints]


def apple_in_arm_frame(env):
    return _to_arm(env, task(env).apple_position() - torch.tensor(c.ARM_ORIGIN, device=env.device))


def apple_from_grip(env):
    """From the place between the jaws to the apple centre, in the gripper frame."""
    t = task(env)
    return quat_apply_inverse(t.robot.data.body_quat_w.torch[:, t.gripper], t.apple_position() - t.grip_position())


def apple_to_drop(env):
    return _to_arm(env, task(env).drop - task(env).apple_position())


def apple_radius(env):
    return task(env).radius[:, None]


def fold_offset(env):
    t = task(env)
    return t.stowed_pose[:5] - t.joint_pos()[:, :5]


def milestone_flags(env):
    return task(env).flags().float()


def privileged(env):
    """For the critic only: jaw contacts and apple velocity."""
    fixed, moving = task(env).contacts()
    velocity = _to_arm(env, env.scene['apple'].data.root_lin_vel_w.torch)
    return torch.cat((torch.stack((fixed, moving), dim=-1).float(), velocity), dim=-1)


# Rewards
class progress(ManagerTermBase):
    """Pay the decrease of a distance: gripper to apple, then apple to drop point, then arm to stowed pose.

    A difference gives no reason to hover, and the same signal far from the goal as close to it.
    """

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.previous = torch.full((env.num_envs,), math.nan, device=env.device)
        self.stage = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)

    def reset(self, env_ids=None):
        self.previous[slice(None) if env_ids is None else env_ids] = math.nan

    def __call__(self, env, distance_scale=0.01, fold_scale=0.05):
        t = task(env)
        apple = t.apple_position()
        to_apple = torch.linalg.vector_norm(t.grip_position() - apple, dim=-1) / distance_scale
        to_drop = torch.linalg.vector_norm(apple - t.drop, dim=-1) / distance_scale
        to_stowed = torch.linalg.vector_norm(t.fold_error(), dim=-1) / fold_scale
        stage = t.grasped.long() + (t.grasped & t.in_basket).long()
        stage = torch.where(t.in_basket, 2, stage)
        value = torch.where(stage == 0, to_apple, torch.where(stage == 1, to_drop, to_stowed))
        gain = (self.previous - value).clamp(-1.0, 1.0).nan_to_num(0.0)
        gain = torch.where(stage == self.stage, gain, 0.0)
        self.previous, self.stage = value, stage
        return gain


def held_near_drop(env, std=0.10):
    """Bring the held apple to the drop point, until it is in the basket."""
    t = task(env)
    fixed, moving = t.contacts()
    error = torch.linalg.vector_norm(t.apple_position() - t.drop, dim=-1)
    return torch.where(t.grasped & fixed & moving & ~t.in_basket, torch.exp(-error / std), 0.0)


class milestones(ManagerTermBase):
    """Pay grasp, lift and basket once per episode, 1:2:8 (less for a badly placed apple), except those the episode started with."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.paid = torch.zeros(env.num_envs, 3, dtype=torch.bool, device=env.device)
        self.started = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)

    def reset(self, env_ids=None):
        self.started[slice(None) if env_ids is None else env_ids] = False

    def __call__(self, env):
        reached = task(env).flags()
        worth = torch.tensor((1.0, 2.0, 8.0), device=env.device).repeat(env.num_envs, 1)
        worth[:, 2] *= task(env).well_placed()
        new = ((reached & ~self.paid) * worth).sum(-1)
        reward = torch.where(self.started, new, 0.0)
        self.paid, self.started[:] = reached.clone(), True
        return reward


class high_release(ManagerTermBase):
    """Cost, once, of an apple let go more than `GENTLE_GAP` above the floor of the crate: 1 per 10 cm, at most 3."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.arrived = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)

    def reset(self, env_ids=None):
        self.arrived[slice(None) if env_ids is None else env_ids] = True   # nothing to pay on the first step

    def __call__(self, env):
        t = task(env)
        new = t.in_basket & ~self.arrived
        self.arrived = t.in_basket.clone()
        return torch.where(new, ((t.release_gap() - c.GENTLE_GAP) / 0.10).clamp(0.0, 3.0), 0.0)


def success_reward(env):
    return task(env).success * (0.2 + 0.8 * task(env).well_placed())


# Terminations
class success(ManagerTermBase):
    """Apple released in the basket and arm folded for a third of a second. Updates the milestones."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.log = None

    def __call__(self, env):
        t = task(env)
        t.update()
        log = env.extras.setdefault('log', {})
        for name in ('grasped', 'lifted', 'in_basket'):
            log[f'Metrics/{name}'] = getattr(t, name).float().mean()
        if t.success.any():
            log['Metrics/release_error'] = t.release_error()[t.success].mean()
        return t.success


def apple_lost(env):
    """Apple dropped after the lift, or pushed out of reach."""
    t = task(env)
    position = t.apple_position()
    on_ground = position[:, 2] < t.radius + 0.02
    (x0, x1), (y0, y1) = c.PICK_ZONE
    x, y = position[:, 0], position[:, 1]
    outside = (x < x0 - 0.12) | (x > x1 + 0.12) | (y < y0 - 0.20) | (y > y1 + 0.20)
    return on_ground & (t.lifted | outside)


def arm_hit(env):
    return task(env).hit


# Resets
class reset_pick(ManagerTermBase):
    """Start folded or looking at a random apple, or (training) in the middle of a recorded pick."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        resets = task(env).resets
        if resets is not None:
            # Rows of one apple size, one filling of the crate and one phase: together, from `start`, `count` of them.
            key = (resets['size'].long() * c.PILE_COUNT + resets['pile'].long()) * len(c.PHASES) + resets['phase'].long()
            keys = len(c.DIAMETERS) * c.PILE_COUNT * len(c.PHASES)
            self.order = key.argsort()
            self.count = torch.bincount(key, minlength=keys)
            self.start = self.count.cumsum(0) - self.count

    def __call__(self, env, env_ids, recorded_share=0.8, look_share=0.0, joint_noise=0.03, fixed_starts=False):
        t = task(env)
        ids = torch.arange(env.num_envs, device=env.device)[slice(None) if env_ids is None else env_ids]
        n = len(ids)
        generator = None
        if fixed_starts:
            generator = torch.Generator(device=env.device).manual_seed(17)
        # Draw for every environment so that fixed starts depend on the environment only.
        draws = torch.rand(env.num_envs, 8, device=env.device, generator=generator)[ids]
        low, high = draws.new_tensor(c.PICK_ZONE).T
        xy = low + draws[:, :2] * (high - low)
        joints = t.stowed_pose.expand(n, -1).clone()
        # Or where the robot looks at the apple, above its quarter of the zone. The camera of the robot is off by 3 cm at most.
        centres, poses = draws.new_tensor([look[0] for look in c.LOOKS]), draws.new_tensor([look[1] for look in c.LOOKS])
        look = torch.rand(env.num_envs, device=env.device, generator=generator)[ids] < look_share
        joints[look] = poses[torch.cdist(xy[look], centres).argmin(-1)]
        joints += (2 * draws[:, 2:8] - 1) * joint_noise
        joints[:, 5] = joints[:, 5].clamp_min(0.0)
        target = joints.clone()
        apple = torch.cat((xy, c.rest_height(xy, t.radius[ids], t.bumps[ids], torch)[:, None] + 0.001), dim=-1)
        phase = torch.zeros(n, dtype=torch.long, device=env.device)
        if t.resets is not None and recorded_share > 0:
            phase = torch.randint(1, len(c.PHASES), (n,), device=env.device)
            phase[torch.rand(n, device=env.device) >= recorded_share] = 0
            key = t.combination[ids] * len(c.PHASES) + phase
            phase = torch.where(self.count[key] > 0, phase, 0)
            chosen = (phase > 0).nonzero()[:, 0]
            if len(chosen):
                key = key[chosen]
                picked = self.order[self.start[key] + (torch.rand(len(chosen), device=env.device) * self.count[key]).long()]
                joints[chosen], target[chosen] = t.resets['joints'][picked], t.resets['target'][picked]
                apple[chosen] = t.resets['apple'][picked]
                # Recorded over other bumps: never start inside the ground.
                floor = c.rest_height(apple[chosen, :2], t.radius[ids[chosen]], t.bumps[ids[chosen]], torch)
                apple[chosen, 2] = torch.maximum(apple[chosen, 2], floor)
        write_state(env, ids, joints, target, apple)
        t.restore(ids, phase)


def write_state(env, ids, joints, target, apple):
    t = task(env)
    zeros = torch.zeros_like(joints)
    order = t.joints
    t.robot.write_joint_position_to_sim_index(position=joints, joint_ids=order, env_ids=ids)
    t.robot.write_joint_velocity_to_sim_index(velocity=zeros, joint_ids=order, env_ids=ids)
    t.robot.set_joint_position_target_index(target=target, joint_ids=order, env_ids=ids)
    t.robot.set_joint_velocity_target_index(target=zeros, joint_ids=order, env_ids=ids)
    pose = torch.zeros(len(ids), 7, device=env.device)
    pose[:, :3] = apple + env.scene.env_origins[ids]
    pose[:, 6] = 1.0
    t.apple.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)
    t.apple.write_root_velocity_to_sim_index(root_velocity=torch.zeros(len(ids), 6, device=env.device), env_ids=ids)


__all__ = [name for name in dir() if not name.startswith('_')]
