"""Task `ApplePic-Pick-Apple-SO101`: pick an apple from the ground, drop it in the basket, fold the arm (M17).

`ApplePic-Pick-Apple-SO101-Robust` is the same task with imperfect camera, encoders and motors (M18).

Adapted from the vial task of NVIDIA's IsaacLabTutorial (Apache-2.0).
"""

import gymnasium as gym

for name, env_cfg, agent_cfg in (
        ('ApplePic-Pick-Apple-SO101', 'env_cfg:PickAppleEnvCfg', 'PickApplePPORunnerCfg'),
        ('ApplePic-Pick-Apple-SO101-Robust', 'robust_cfg:RobustPickAppleEnvCfg', 'RobustPickApplePPORunnerCfg')):
    gym.register(
        id=name,
        entry_point='isaaclab.envs:ManagerBasedRLEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': f'{__name__}.{env_cfg}',
            'rsl_rl_cfg_entry_point': f'{__name__}.agent_cfg:{agent_cfg}',
            'default_agent': 'rsl_rl',
        },
    )
