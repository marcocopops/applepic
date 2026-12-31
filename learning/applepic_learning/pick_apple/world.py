"""Newton side of the scene: contact model, and what differs from world to world (apple size, ground)."""

import weakref

import numpy as np
import torch

import isaaclab.sim as sim_utils
from isaaclab.physics import PhysicsEvent
from isaaclab.sim.utils import clone
from isaaclab.utils.configclass import configclass

from isaaclab_newton.physics import NewtonBuilderCfg

from . import constants as c

_managers = weakref.WeakSet()
CONTACT_STIFFNESS, CONTACT_DAMPING = 1.57e5, 1.12e3   # tutorial, also used by the M16 study
SOLIMP = (0.7, 0.95, 0.0001, 0.5, 2.0)


seed = 0   # of the grounds; evaluations use another one


def world_variation(num_worlds):
    """Fixed properties of each world, the same at every start: apple size, bumps, ground, crate."""
    rng = np.random.default_rng(seed)
    size, pile = np.arange(num_worlds) % len(c.DIAMETERS), np.arange(num_worlds) // len(c.DIAMETERS) % c.PILE_COUNT
    known = {}
    for pair in set(zip(size.tolist(), pile.tolist())):
        known[pair] = c.filling(seed, *pair)
    pairs = list(zip(size.tolist(), pile.tolist()))
    (x0, x1), (y0, y1) = c.PICK_ZONE
    return {
        'radius': np.array(c.DIAMETERS)[size] / 2,
        'size': size, 'pile': pile,
        'others': np.stack([known[pair][0] for pair in pairs]),       # apples already in the crate
        'drop': np.stack([known[pair][1] for pair in pairs]),         # where this one has to be let go
        'bumps': np.stack([rng.uniform(x0 - 0.05, x1 + 0.05, (num_worlds, c.BUMPS)),
                           rng.uniform(y0 - 0.05, y1 + 0.05, (num_worlds, c.BUMPS)),
                           rng.uniform(*c.BUMP_HEIGHT_RANGE, (num_worlds, c.BUMPS))], axis=-1),
        'ground': np.stack([rng.uniform(*limits, num_worlds) for limits in (
            c.GROUND_FRICTION_RANGE, c.TORSIONAL_FRICTION_RANGE, c.ROLLING_FRICTION_RANGE)], axis=-1),
    }


def _set_up_model(_event):
    import warp as wp

    sim = sim_utils.SimulationContext.instance()
    builder = sim.get_or_create_backend(NewtonBuilderCfg(physics_cfg=sim.cfg.physics))
    worlds = max(builder.shape_world) + 1
    variation = world_variation(worlds)
    count = len(builder.shape_body)
    priority, condim = {}, {}
    for shape in range(count):
        world, label = builder.shape_world[shape], builder.shape_label[shape]
        builder.shape_material_ke[shape] = CONTACT_STIFFNESS
        builder.shape_material_kd[shape] = CONTACT_DAMPING
        # Without priority a contact takes the larger friction of the pair: the pads get theirs from the apple.
        builder.shape_material_mu[shape] = 0.3
        builder.shape_material_mu_torsional[shape] = builder.shape_material_mu_rolling[shape] = 0.0
        if world < 0:
            continue
        if '/Apple/' in label:
            radius = float(variation['radius'][world])
            builder.shape_scale[shape] = (radius, *list(builder.shape_scale[shape])[1:])
            body = builder.shape_body[shape]
            inertia = 0.4 * builder.body_mass[body] * radius**2
            builder.body_inertia[body] = wp.mat33(np.eye(3) * inertia)
            builder.body_inv_inertia[body] = wp.mat33(np.eye(3) / inertia)
        if '/Ground/' in label or '/Mound' in label:
            sliding, torsional, rolling = map(float, variation['ground'][world])
            builder.shape_material_mu[shape] = sliding
            builder.shape_material_mu_torsional[shape] = torsional
            builder.shape_material_mu_rolling[shape] = rolling
            priority[shape], condim[shape] = 1, 6     # the ground imposes its friction and resists rolling
        if '/Other' in label:
            # Spawned at `OUT_OF_THE_WAY`.
            x, y, z, diameter = variation['others'][world][int(label.split('/Other', 1)[1][0])]
            transform = np.array(list(builder.shape_transform[shape]))
            transform[:3] += np.array([x, y, z]) - c.OUT_OF_THE_WAY
            builder.shape_transform[shape] = wp.transform(*transform)
            builder.shape_scale[shape] = (diameter / 2, *list(builder.shape_scale[shape])[1:])
        if '/Mound' in label:
            # Spawned with their tops at the centre of the zone, level with the ground: shift each one.
            x, y, height = variation['bumps'][world][int(label.split('/Mound', 1)[1][0])]
            transform = np.array(list(builder.shape_transform[shape]))
            transform[:3] += (x - np.mean(c.PICK_ZONE[0]), y - np.mean(c.PICK_ZONE[1]), height)
            builder.shape_transform[shape] = wp.transform(*transform)
    attributes = builder.custom_attributes
    attributes['mujoco:geom_solimp'].values = dict.fromkeys(range(count), SOLIMP)
    attributes['mujoco:geom_priority'].values = priority
    attributes['mujoco:condim'].values = {shape: condim.get(shape, 3) for shape in range(count)}


def register():
    """Call `_set_up_model` when the Newton model is built. Spawning is the last moment to ask for it."""
    manager = sim_utils.SimulationContext.instance().backend_manager
    if manager not in _managers:
        manager.register_callback(_set_up_model, PhysicsEvent.MODEL_INIT, name='applepic_world')
        _managers.add(manager)


def variation_tensors(env):
    """`world_variation` as tensors on the device of the environment."""
    if not hasattr(env, '_applepic_variation'):
        env._applepic_variation = {name: torch.as_tensor(value, dtype=torch.long if name in ('size', 'pile') else torch.float32,
                                                         device=env.device)
                                   for name, value in world_variation(env.num_envs).items()}
    return env._applepic_variation


@clone
def spawn_so101(prim_path, cfg, translation=None, orientation=None, **kwargs):
    """The arm asset with colliders on the gripper and the jaw only, as in the tutorial."""
    from pxr import Usd, UsdPhysics

    from isaaclab.sim.spawners.from_files.from_files import spawn_from_usd

    register()
    robot = spawn_from_usd(prim_path, cfg, translation=translation, orientation=orientation, **kwargs)
    for prim in Usd.PrimRange(robot):
        link = prim.GetPath().MakeRelativePath(robot.GetPath()).pathString.split('/', 1)[0]
        if prim.HasAPI(UsdPhysics.CollisionAPI) and link not in ('gripper', 'moving_jaw_so101_v1'):
            prim.RemoveAPI(UsdPhysics.CollisionAPI)
            prim.RemoveAPI(UsdPhysics.MeshCollisionAPI)
            prim.RemoveProperty('physics:collisionEnabled')
            prim.RemoveProperty('physics:approximation')
    return robot


@configclass
class SO101SpawnCfg(sim_utils.UsdFileCfg):
    func = spawn_so101
