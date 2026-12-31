"""M17: does the trained policy pick apples for physical reasons? Success, torques, grip and speeds, from fixed starts.

    env -u PYTHONPATH .venv/bin/python scripts/m17_check.py --policy <run>/exported/policy.pt [--substeps 8] [--friction 0.6 0.6]

`--substeps 8` doubles the physics rate (480 to 960 Hz): a policy that uses a solver error fails there.
"""

import argparse
import json
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

from applepic_learning import so101
from isaaclab.utils.math import quat_apply


def distance(points, boxes):
    """From points (n, k, 3) to the nearest box, 0 inside."""
    outside = (boxes[:, 0] - points[:, :, None]).clamp_min(0) + (points[:, :, None] - boxes[:, 1]).clamp_min(0)
    return torch.linalg.vector_norm(outside, dim=-1).amin(-1)


def quantiles(values, decimals=2):
    return torch.quantile(values, torch.tensor([0.05, 0.5, 0.95], device=values.device)).round(decimals=decimals).tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--policy', type=Path, required=True, help='TorchScript export of isaaclab play')
    parser.add_argument('--robust', action='store_true', help='with the perturbations of M18')
    parser.add_argument('--look', action='store_true', help='start where the robot looks at the apple (R3), not folded')
    parser.add_argument('--num_envs', type=int, default=1024)
    parser.add_argument('--substeps', type=int, default=4, help='physics steps per 1/120 s')
    parser.add_argument('--friction', type=float, nargs=2, help='range of the friction of the pads on the apple')
    parser.add_argument('--output', type=Path)
    add_launcher_args(parser)
    args = parser.parse_args()

    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import constants as c, mdp, world
    from applepic_learning.pick_apple.env_cfg import PickAppleEnvCfg
    from applepic_learning.pick_apple.robust_cfg import RobustPickAppleEnvCfg

    cfg = RobustPickAppleEnvCfg() if args.robust else PickAppleEnvCfg()
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = args.num_envs, args.device or 'cuda:0', 11
    cfg.sim.physics.num_substeps = args.substeps
    cfg.events.pick.params.update(recorded_share=0.0, look_share=float(args.look), fixed_starts=True)
    if args.friction:
        for name in ('static_friction_range', 'dynamic_friction_range'):
            cfg.events.apple_friction.params[name] = tuple(args.friction)
    world.seed = 1
    with launch_simulation(cfg, args):
        env = ManagerBasedRLEnv(cfg)
        policy = torch.jit.load(str(args.policy), map_location=env.device).eval()
        observations, _ = env.reset()
        t = mdp.task(env)
        data = t.robot.data
        limit = data.joint_effort_limits.torch[0, t.joints]
        n, device = env.num_envs, env.device
        opened = torch.ones(n, dtype=torch.bool, device=device)
        won = torch.zeros_like(opened)
        torque_peak, speed_peak = torch.zeros(6, device=device), torch.zeros(6, device=device)
        torque_sum, held_steps = torch.zeros(6, device=device), 0
        height_peak, force_peak = torch.zeros(n, device=device), torch.zeros(n, device=device)
        offsets = []
        gripped_height, carry_speed = torch.zeros(n, device=device), torch.zeros(n, device=device)
        release_error, release_room = torch.full((n,), 9.0, device=device), torch.zeros(n, device=device)
        fall_speed = torch.zeros(n, device=device)
        mast = torch.tensor([c.HEAD, c.BOOM], device=device)
        apple_gap, arm_gap = torch.full((n,), 9.0, device=device), torch.full((n,), 9.0, device=device)
        for _ in range(int(cfg.episode_length_s / env.step_dt)):
            with torch.inference_mode():
                action = policy(observations['policy']).clamp(-1.0, 1.0)
            observations, _, terminated, timeout, _ = env.step(action)
            fixed, moving = t.contacts()
            position = t.apple_position()
            # Environments that just ended were reset: leave them out.
            live = opened & ~(terminated | timeout)
            held = live & t.grasped & fixed & moving & (position[:, 2] > 0.10)
            stiffness, damping = data.joint_stiffness.torch[:, t.joints], data.joint_damping.torch[:, t.joints]
            torque = (stiffness * (mdp.joint_target(env) - t.joint_pos())
                      - damping * data.joint_vel.torch[:, t.joints]).clamp(-limit, limit).abs()
            if live.any():
                torque_peak = torch.maximum(torque_peak, torque[live].amax(0))
                speed_peak = torch.maximum(speed_peak, data.joint_vel.torch[live][:, t.joints].abs().amax(0))
                height_peak = torch.where(live, torch.maximum(height_peak, position[:, 2]), height_peak)
            if held.any():
                torque_sum += torque[held].sum(0)
                held_steps += int(held.sum())
                offsets.append(mdp.apple_from_grip(env)[held])
                forces = torch.stack([torch.linalg.vector_norm(env.scene.sensors[name].data.force_matrix_w.torch, dim=-1)
                                      .reshape(n, -1).amax(-1) for name in ('fixed_jaw_contact', 'moving_jaw_contact')])
                force_peak = torch.where(held, torch.maximum(force_peak, forces.amax(0)), force_peak)
            # Release: last height above the crate floor with both jaws on the apple, then its top speed on the way to the basket.
            gripped_height = torch.where(held & ~t.in_basket, t.release_gap(), gripped_height)
            placing = held & ~t.in_basket
            release_error = torch.where(placing, t.release_error(), release_error)
            room = torch.linalg.vector_norm(t.others[..., :2] - position[:, None, :2], dim=-1) - t.others[..., 3] / 2 - t.radius[:, None]
            release_room = torch.where(placing, torch.where(t.others[..., 2] > 0, room, 1.0).amin(-1), release_room)
            speed = torch.linalg.vector_norm(t.apple.data.root_lin_vel_w.torch, dim=-1)
            free = live & t.lifted & ~(fixed | moving)
            fall_speed = torch.where(free, torch.maximum(fall_speed, speed), fall_speed)
            carry_speed = torch.where(held, torch.maximum(carry_speed, speed), carry_speed)
            # Smallest distance to the camera and its mast.
            gap = distance(position[:, None], mast).amin(1) - t.radius
            apple_gap = torch.where(live, torch.minimum(apple_gap, gap), apple_gap)
            body = data.body_pos_w.torch[:, t.links] - env.scene.env_origins[:, None]
            points = body[:, :, None] + quat_apply(
                data.body_quat_w.torch[:, t.links][:, :, None].expand(-1, -1, t.link_points.shape[1], -1).contiguous(),
                t.link_points[None].expand(n, -1, -1, -1).contiguous())
            gap = distance(points.reshape(n, -1, 3), mast).amin(1)
            arm_gap = torch.where(live, torch.minimum(arm_gap, gap), arm_gap)
            ended = opened & (terminated | timeout)
            won |= ended & env.termination_manager.get_term('success')
            opened &= ~ended
            if not opened.any():
                break
        offsets = torch.cat(offsets)
        others = (t.others[..., 2] > 0).sum(-1)
        share = 100 / limit
        result = {
            'episodes': n, 'physics_hz': 120 * args.substeps, 'friction': args.friction or 'training range',
            'robust': args.robust, 'success_rate': round(won.float().mean().item(), 4),
            'success_by_apples_in_crate': {k: round(won[others == k].float().mean().item(), 3) for k in range(c.OTHERS + 1)},
            'placed_rate': round((won & (release_error < 0.05)).float().mean().item(), 4),
            'placed_by_apples_in_crate': {k: round((won & (release_error < 0.05))[others == k].float().mean().item(), 3)
                                          for k in range(c.OTHERS + 1)},
            'release_error_p5_p50_p95_m': quantiles(release_error[won]),
            'released_over_another_apple': round((release_room[won] < 0).float().mean().item(), 3),
            'peak_torque_percent': dict(zip(so101.JOINTS, (torque_peak * share).round(decimals=1).tolist())),
            'mean_torque_holding_percent': dict(zip(
                so101.JOINTS, (torque_sum / held_steps * share).round(decimals=1).tolist())),
            'peak_speed_rad_s': dict(zip(so101.JOINTS, speed_peak.round(decimals=2).tolist())),
            'median_peak_grip_force_n': round(force_peak[won].median().item(), 1),
            'max_grip_force_n': round(force_peak.max().item(), 1),
            'median_peak_height_m': round(height_peak[won].median().item(), 3),
            'lowest_peak_height_m': round(height_peak[won].min().item(), 3),
            'apple_from_grip_point_p5_p95_mm': (1000 * torch.quantile(
                offsets[torch.randperm(len(offsets))[:100_000]], torch.tensor([0.05, 0.95], device=device), dim=0)
                ).round(decimals=1).tolist(),
            'apple_to_camera_p5_p50_p95_m': quantiles(apple_gap, 3),
            'arm_to_camera_p5_p50_p95_m': quantiles(arm_gap, 3),
            'episodes_touching_camera': round(((apple_gap < 0.002) | (arm_gap < 0.002)).float().mean().item(), 3),
            'release_gap_above_the_floor_p5_p50_p95_m': quantiles(gripped_height[won]),
            'falling_speed_p5_p50_p95_m_s': quantiles(fall_speed[won]),
            'carrying_speed_p5_p50_p95_m_s': quantiles(carry_speed[won])}
        env.close()
    text = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(text + '\n')
    print('M17_CHECK=' + json.dumps(result))


if __name__ == '__main__':
    main()
