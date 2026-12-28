"""Scene and settings of the apple task. Robot frame of M16: x forward from the wheel axis, y left, z up."""

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs.mdp.actions.actions_cfg import RelativeJointPositionActionCfg
from isaaclab.managers import EventTermCfg, ObservationGroupCfg, ObservationTermCfg, RewardTermCfg
from isaaclab.managers import SceneEntityCfg, TerminationTermCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils.configclass import configclass
from isaaclab.visualizers import VisualizerCfg
from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg, NewtonCollisionPipelineCfg

from isaaclab_assets.robots.so101 import SO101_CFG

from ..chassis import BOXES
from ..so101 import JOINTS
from . import constants as c
from . import mdp
from .world import SO101SpawnCfg

ORANGE, GREY, BROWN = (0.95, 0.55, 0.1), (0.35, 0.35, 0.38), (0.5, 0.33, 0.18)
CENTRE = tuple(sum(limits) / 2 for limits in c.PICK_ZONE)


def box(name, low, high, color):
    """Static box from its lower to its upper corner."""
    return AssetBaseCfg(
        prim_path=f'{{ENV_REGEX_NS}}/{name}',
        spawn=sim_utils.CuboidCfg(
            size=tuple(b - a for a, b in zip(low, high)),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color)),
        init_state=AssetBaseCfg.InitialStateCfg(pos=tuple((a + b) / 2 for a, b in zip(low, high))))


def bump(index):
    """Top of a large sphere, level with the ground; `world.py` moves it."""
    return AssetBaseCfg(
        prim_path=f'{{ENV_REGEX_NS}}/Mound{index}',
        spawn=sim_utils.SphereCfg(
            radius=c.BUMP_RADIUS, collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.25, 0.5, 0.2))),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(*CENTRE, -c.BUMP_RADIUS)))


def jaw_contact(link):
    return ContactSensorCfg(prim_path=f'{{ENV_REGEX_NS}}/Robot/{link}',
                            filter_prim_paths_expr=['{ENV_REGEX_NS}/Apple'], history_length=1)


(X0, Y0, Z0), (X1, Y1, Z1) = c.BASKET
W = c.WALL


@configclass
class PickAppleSceneCfg(InteractiveSceneCfg):
    robot = SO101_CFG.replace(
        prim_path='{ENV_REGEX_NS}/Robot',
        spawn=SO101SpawnCfg(**{**vars(SO101_CFG.spawn), 'func': SO101SpawnCfg().func, 'make_uninstanceable': True,
                               'activate_contact_sensors': True}),
        init_state=SO101_CFG.init_state.replace(
            pos=c.ARM_ORIGIN, rot=(0.0, 0.0, 0.7071068, 0.7071068), joint_pos=dict(zip(JOINTS, c.STOWED))),
        actuators={'servos': SO101_CFG.actuators['usd'].replace(joint_effort_limit=c.EFFORT_LIMIT)})
    apple = RigidObjectCfg(
        prim_path='{ENV_REGEX_NS}/Apple',
        spawn=sim_utils.SphereCfg(
            radius=0.0375, rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(), mass_props=sim_utils.MassCfg(mass=0.185),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(), activate_contact_sensors=True,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.08, 0.06))),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(*CENTRE, 0.05)))

    ground = box('Ground', (-0.4, -0.7, -0.05), (1.2, 0.9, 0.0), (0.3, 0.55, 0.25))
    bump0, bump1, bump2, bump3, bump4, bump5 = (bump(i) for i in range(c.BUMPS))
    chassis = box('Chassis', *BOXES['chassis'], ORANGE)
    bumper = box('Bumper', *BOXES['bumper'], GREY)
    mast = box('Mast', *BOXES['mast'], GREY)
    camera_head = box('CameraHead', *BOXES['camera'], GREY)
    basket_floor = box('BasketFloor', (X0, Y0, Z0), (X1, Y1, Z0 + W), BROWN)
    basket_back = box('BasketBack', (X0, Y0, Z0), (X0 + W, Y1, Z1), BROWN)
    basket_front = box('BasketFront', (X1 - W, Y0, Z0), (X1, Y1, Z1), BROWN)
    basket_right = box('BasketRight', (X0, Y0, Z0), (X1, Y0 + W, Z1), BROWN)
    basket_left = box('BasketLeft', (X0, Y1 - W, Z0), (X1, Y1, Z1), BROWN)

    fixed_jaw_contact = jaw_contact('gripper')
    moving_jaw_contact = jaw_contact('moving_jaw_so101_v1')
    light = AssetBaseCfg(prim_path='/World/Light', spawn=sim_utils.DomeLightCfg(intensity=400.0))
    sun = AssetBaseCfg(prim_path='/World/Sun', spawn=sim_utils.DistantLightCfg(intensity=600.0, angle=10.0),
                       init_state=AssetBaseCfg.InitialStateCfg(rot=(0.325, 0.325, 0.0, 0.888)))


@configclass
class ActionsCfg:
    joints = RelativeJointPositionActionCfg(
        asset_name='robot', joint_names=list(JOINTS), preserve_order=True, scale=dict(c.ACTION_SCALE),
        use_zero_offset=True)


ALL_JOINTS = SceneEntityCfg('robot', joint_names=list(JOINTS), preserve_order=True)


@configclass
class PolicyCfg(ObservationGroupCfg):
    """What the robot can know: its joints, where the apple is, its size, and what it has done so far."""

    joint_pos = ObservationTermCfg(func=mdp.joint_pos, params={'asset_cfg': ALL_JOINTS})
    joint_vel = ObservationTermCfg(func=mdp.joint_vel, params={'asset_cfg': ALL_JOINTS})
    joint_target = ObservationTermCfg(func=mdp.joint_target)
    previous_action = ObservationTermCfg(func=mdp.last_action)
    gripper = ObservationTermCfg(func=mdp.body_state_b, params={
        'body_asset_cfg': SceneEntityCfg('robot', body_names='gripper'), 'base_asset_cfg': SceneEntityCfg('robot')})
    apple = ObservationTermCfg(func=mdp.apple_in_arm_frame)
    apple_from_grip = ObservationTermCfg(func=mdp.apple_from_grip)
    apple_to_drop = ObservationTermCfg(func=mdp.apple_to_drop)
    apple_radius = ObservationTermCfg(func=mdp.apple_radius)
    fold_offset = ObservationTermCfg(func=mdp.fold_offset)
    milestones = ObservationTermCfg(func=mdp.milestone_flags)

    def __post_init__(self):
        self.enable_corruption = False
        self.concatenate_terms = True


@configclass
class CriticCfg(PolicyCfg):
    privileged = ObservationTermCfg(func=mdp.privileged)


@configclass
class ObservationsCfg:
    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class EventsCfg:
    apple_friction = EventTermCfg(func=mdp.randomize_rigid_body_material, mode='reset', params={
        'asset_cfg': SceneEntityCfg('apple'), 'static_friction_range': c.PAD_FRICTION_RANGE,
        'dynamic_friction_range': c.PAD_FRICTION_RANGE, 'restitution_range': (0.0, 0.0), 'num_buckets': 64})
    apple_mass = EventTermCfg(func=mdp.randomize_rigid_body_mass, mode='reset', params={
        'asset_cfg': SceneEntityCfg('apple'), 'mass_distribution_params': c.MASS_RANGE, 'operation': 'abs'})
    pick = EventTermCfg(func=mdp.reset_pick, mode='reset', params={'recorded_share': 0.8})


@configclass
class RewardsCfg:
    """The weights of the tutorial, multiplied by the 1/30 s step inside Isaac Lab."""

    progress = RewardTermCfg(func=mdp.progress, weight=1.0)
    held_near_drop = RewardTermCfg(func=mdp.held_near_drop, weight=0.1)
    milestones = RewardTermCfg(func=mdp.milestones, weight=10.0)
    success = RewardTermCfg(func=mdp.success_reward, weight=200.0)
    failure = RewardTermCfg(func=mdp.is_terminated_term, weight=-50.0,
                            params={'term_keys': ['apple_lost', 'arm_hit']})
    high_release = RewardTermCfg(func=mdp.high_release, weight=-60.0)
    action_rate = RewardTermCfg(func=mdp.action_rate_l2, weight=-0.002)
    joint_velocity = RewardTermCfg(func=mdp.joint_vel_l2, weight=-0.0002)
    joint_limits = RewardTermCfg(func=mdp.joint_pos_limits, weight=-1.0)


@configclass
class TerminationsCfg:
    success = TerminationTermCfg(func=mdp.success)   # first: it updates the milestones
    apple_lost = TerminationTermCfg(func=mdp.apple_lost)
    arm_hit = TerminationTermCfg(func=mdp.arm_hit)
    unstable_robot = TerminationTermCfg(func=mdp.abnormal_robot_state)
    time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)


@configclass
class PickAppleEnvCfg(ManagerBasedRLEnvCfg):
    scene: PickAppleSceneCfg = PickAppleSceneCfg(num_envs=4096, env_spacing=2.0, replicate_physics=True)
    actions: ActionsCfg = ActionsCfg()
    observations: ObservationsCfg = ObservationsCfg()
    events: EventsCfg = EventsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self):
        self.decimation = 4                 # the policy runs at 30 Hz
        self.episode_length_s = 20.0
        self.is_finite_horizon = False
        self.sim.dt = 1.0 / 120.0
        self.sim.render_interval = self.decimation
        # M16: apples slip out with the pyramidal cone at 240 Hz of the tutorial, and hold with this.
        self.sim.physics = NewtonCfg(
            solver_cfg=MJWarpSolverCfg(solver='newton', integrator='implicitfast', cone='elliptic', impratio=10.0,
                                       njmax=200, nconmax=60, iterations=50, ls_iterations=50,
                                       use_mujoco_contacts=False),
            collision_cfg=NewtonCollisionPipelineCfg(), num_substeps=4, collision_decimation=1)
        self.sim.default_visualizer_cfg = VisualizerCfg(eye=(1.5, 1.1, 0.9), lookat=(0.45, 0.15, 0.15))

    def play_mode(self):
        """Watch or evaluate: every episode starts folded, in front of an apple."""
        from . import evaluation, world

        requested = self.scene.num_envs
        super().play_mode()
        world.seed = 1                      # grounds never seen in training
        self.scene.num_envs = requested if evaluation.ACTIVE else min(requested, 16)
        self.events.pick.params.update(recorded_share=0.0, fixed_starts=evaluation.ACTIVE)
