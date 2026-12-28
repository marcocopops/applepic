"""PPO settings: those of the tutorial's state teacher."""

from isaaclab.utils.configclass import configclass

from isaaclab_tutorial.tasks.place_vial.config.so101.agents.rsl_rl_ppo_cfg import SO101StatePPORunnerCfg


@configclass
class PickApplePPORunnerCfg(SO101StatePPORunnerCfg):
    max_iterations = 800
    experiment_name = 'pick_apple_state'


@configclass
class RobustPickApplePPORunnerCfg(PickApplePPORunnerCfg):
    experiment_name = 'pick_apple_robust'
