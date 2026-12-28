"""Task `ApplePic-Pick-Apple-SO101`: pick an apple from the ground, drop it in the basket, fold the arm (M17).

Adapted from the vial task of NVIDIA's IsaacLabTutorial (Apache-2.0).
"""

import gymnasium as gym

gym.register(
    id='ApplePic-Pick-Apple-SO101',
    entry_point='isaaclab.envs:ManagerBasedRLEnv',
    disable_env_checker=True,
    kwargs={
        'env_cfg_entry_point': f'{__name__}.env_cfg:PickAppleEnvCfg',
        'rsl_rl_cfg_entry_point': f'{__name__}.agent_cfg:PickApplePPORunnerCfg',
        'default_agent': 'rsl_rl',
    },
)
