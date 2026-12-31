"""Robust variant of the apple task (M18): imperfect camera, encoders and motors. Same sizes as M17, to continue it."""

from isaaclab.managers import EventTermCfg, ObservationTermCfg, RewardTermCfg, SceneEntityCfg
from isaaclab.utils.configclass import configclass

from ..so101 import JOINTS
from . import constants as c
from . import robust_mdp as mdp
from .env_cfg import CriticCfg, EventsCfg, PickAppleEnvCfg, PolicyCfg, RewardsCfg
from .estimate import CameraError

ARM = SceneEntityCfg('robot', joint_names=list(JOINTS[:5]))
JAW = SceneEntityCfg('robot', joint_names=['gripper'])


@configclass
class RobustPolicyCfg(PolicyCfg):
    """The sizes and the order of `PolicyCfg`, without any exact value of the simulator but the milestones."""

    joint_pos = ObservationTermCfg(func=mdp.encoder_joint_pos)
    joint_target = ObservationTermCfg(func=mdp.encoder_joint_target)
    gripper = ObservationTermCfg(func=mdp.believed_gripper_state)
    apple = ObservationTermCfg(func=mdp.measured_apple)
    apple_from_grip = ObservationTermCfg(func=mdp.averaged_apple_from_grip)
    apple_to_drop = ObservationTermCfg(func=mdp.averaged_apple_to_drop)
    apple_radius = ObservationTermCfg(func=mdp.believed_radius)
    fold_offset = ObservationTermCfg(func=mdp.encoder_fold_offset)


@configclass
class RobustObservationsCfg:
    policy: RobustPolicyCfg = RobustPolicyCfg()
    critic: CriticCfg = CriticCfg()      # exact values: only used in training


@configclass
class RobustEventsCfg(EventsCfg):
    """Ranges of the tutorial's `sim2real` preset for the motors and the encoders, redrawn at every start."""

    arm_gains = EventTermCfg(func=mdp.randomize_actuator_gains, mode='reset', params={
        'asset_cfg': ARM, 'stiffness_distribution_params': (0.85, 1.15), 'damping_distribution_params': (0.7, 1.5),
        'operation': 'scale', 'distribution': 'log_uniform'})
    jaw_gains = EventTermCfg(func=mdp.randomize_actuator_gains, mode='reset', params={
        'asset_cfg': JAW, 'stiffness_distribution_params': (0.6, 1.7), 'damping_distribution_params': (0.7, 1.5),
        'operation': 'scale', 'distribution': 'log_uniform'})
    joint_dynamics = EventTermCfg(func=mdp.randomize_joint_parameters, mode='reset', params={
        'asset_cfg': SceneEntityCfg('robot', joint_names=list(JOINTS)),
        'friction_distribution_params': (0.6, 2.5), 'armature_distribution_params': (0.7, 1.5),
        'operation': 'scale', 'distribution': 'log_uniform'})
    joint_viscosity = EventTermCfg(func=mdp.randomize_joint_viscous_friction, mode='reset', params={
        'asset_cfg': SceneEntityCfg('robot', joint_names=list(JOINTS)), 'scale_range': (0.6, 3.5)})
    senses = EventTermCfg(func=mdp.reset_senses, mode='reset', params={'bound': 0.01})

    def __post_init__(self):
        for name in ('static_friction_range', 'dynamic_friction_range'):
            self.apple_friction.params[name] = c.ROBUST_PAD_FRICTION_RANGE
        self.pick.params.update(recorded_share=0.4, look_share=0.8)


@configclass
class RobustRewardsCfg(RewardsCfg):
    near_camera = RewardTermCfg(func=mdp.near_camera, weight=-5.0, params={'margin': 0.04})
    motor_effort = RewardTermCfg(func=mdp.motor_effort, weight=-0.03)


@configclass
class RobustPickAppleEnvCfg(PickAppleEnvCfg):
    observations: RobustObservationsCfg = RobustObservationsCfg()
    events: RobustEventsCfg = RobustEventsCfg()
    rewards: RobustRewardsCfg = RobustRewardsCfg()
    # Wrist camera of the standing arm: 1 mm in Gazebo. The rest is for the calibration and the flexible parts of a real one.
    camera_error: CameraError = CameraError(noise=0.003, bias=0.012)

    def __post_init__(self):
        super().__post_init__()
        self.episode_length_s = 30.0     # as in the tutorial: worn joints are slower
