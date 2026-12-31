"""M21: record picks of the robust policy in Isaac Lab, as the reference of the observation the robot must rebuild.

    CUDA_VISIBLE_DEVICES="" env -u PYTHONPATH .venv/bin/python scripts/m21_reference.py --device cpu --visualizer none

Exact sensors (M17 task), one environment per apple size. Writes one pick to `src/applepic_skills/test/isaac_pick.npz`:
at each policy step the observation, the action, and the joints, apple and milestones the observation came from.
Also writes `policies/pick_crate.json`: every number of the task that the robot needs next to the policy.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from isaaclab.app import add_launcher_args, launch_simulation

ROOT = Path(__file__).parents[1]


def task_numbers(cfg, gripper_com):
    from applepic_learning import prototype, reach, so101
    from applepic_learning.pick_apple import constants as c, mdp

    numbers = {
        'joints': so101.JOINTS, 'policy_period': cfg.sim.dt * cfg.decimation, 'target_period': cfg.sim.dt,
        'action_scale': [c.ACTION_SCALE[name] for name in so101.JOINTS], 'stowed': c.STOWED,
        'stowed_tolerance': c.STOWED_TOLERANCE, 'arm_origin': c.ARM_ORIGIN, 'arm_quaternion': cfg.scene.robot.init_state.rot,
        'gripper_com': gripper_com, 'fixed_jaw_x': so101.FIXED_JAW_X, 'grip_depth': reach.GRIP_DEPTH,
        'drop_order': prototype.DROP_ORDER, 'drop_gap': c.DROP_GAP, 'crate_origin': c.CRATE_ORIGIN.tolist(),
        'crate_tilt_deg': c.TRAY[0], 'crate_inner': c.CRATE_INNER, 'crate_notch': c.NOTCH, 'lifted_height': c.LIFTED_HEIGHT,
        'grasp_rise': 0.006, 'grasp_steps': mdp.GRASP_STEPS, 'stable_steps': mdp.STABLE_STEPS,
        'pick_zone': c.PICK_ZONE, 'diameters': (c.DIAMETERS[0], c.DIAMETERS[-1])}
    # Rounded: float32 noise would hide real changes in the diffs.
    return json.loads(json.dumps(numbers), parse_float=lambda text: round(float(text), 9))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--policy', type=Path, default=ROOT / 'policies' / 'pick_crate.onnx')
    parser.add_argument('--num_envs', type=int, default=7)
    parser.add_argument('--saved_env', type=int, default=4, help='4 has an 8 cm apple, like the Gazebo orchard')
    parser.add_argument('--output', type=Path, default=ROOT.parent / 'src/applepic_skills/test/isaac_pick.npz')
    add_launcher_args(parser)
    args = parser.parse_args()

    import onnxruntime

    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import mdp, world
    from applepic_learning.pick_apple.env_cfg import PickAppleEnvCfg

    cfg = PickAppleEnvCfg()
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = args.num_envs, args.device or 'cpu', 11
    cfg.events.pick.params.update(recorded_share=0.0, look_share=0.0, fixed_starts=True)
    world.seed = 1
    session = onnxruntime.InferenceSession(str(args.policy), providers=['CPUExecutionProvider'])
    rows = []
    with launch_simulation(cfg, args):
        env = ManagerBasedRLEnv(cfg)
        observations, _ = env.reset()
        t = mdp.task(env)
        data = t.robot.data
        numbers = task_numbers(cfg, data.body_com_pos_b.torch[0, t.gripper].tolist())
        done = np.zeros(args.num_envs, bool)
        won = np.zeros(args.num_envs, bool)
        for _ in range(int(cfg.episode_length_s / env.step_dt)):
            obs = observations['policy'].cpu().numpy()
            action = np.concatenate([session.run(None, {'obs': row[None]})[0] for row in obs]).clip(-1.0, 1.0)
            rows.append({name: np.array(value, np.float32) for name, value in {
                'obs': obs, 'action': action, 'live': ~done,
                'joint_pos': t.joint_pos().cpu(), 'joint_vel': data.joint_vel.torch[:, t.joints].cpu(),
                'joint_target': mdp.joint_target(env).cpu(), 'apple': t.apple_position().cpu(),
                'contacts': torch.stack(t.contacts(), -1).cpu(), 'flags': t.flags().cpu(),
                'radius': t.radius.cpu()}.items()})
            observations, _, terminated, timeout, _ = env.step(torch.as_tensor(action, device=env.device))
            ended = (terminated | timeout).cpu().numpy()
            won |= ~done & ended & env.termination_manager.get_term('success').cpu().numpy()
            done |= ended
            if done.all():
                break
        env.close()
    record = {name: np.stack([row[name] for row in rows]) for name in rows[0]}
    steps = record['live'].astype(bool).sum(0)
    print('M21_REFERENCE', {'won': won.tolist(), 'steps': steps.tolist()})
    i = args.saved_env
    assert won[i], 'the saved environment did not finish its pick'
    args.policy.with_suffix('.json').write_text(json.dumps(numbers, indent=2) + '\n')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, **{name: value[:steps[i], i] for name, value in record.items() if name != 'live'})
    print(args.output, args.output.stat().st_size, 'bytes')


if __name__ == '__main__':
    main()
