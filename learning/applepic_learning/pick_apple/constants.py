"""Numbers of the apple task that the environment, the reset generator and the tests share. No simulator import."""

import json
from pathlib import Path

import numpy as np

from .. import so101
from ..prototype import (BOOM, CHOSEN, CRATE_ORIGIN, CRATE_TURN, DROP_GAP, drop_point, DROP_SPOTS, floor_height, FOLDED, GUIDES, HEAD,
                         PANELS, PICK_ZONE, PILES, TRAINING_PILES, TRAY)

RESETS = Path(__file__).parents[2] / 'logs' / 'r2_resets.pt'    # written by scripts/r2_resets.py

DIAMETERS = tuple(np.round(np.arange(0.060, 0.0901, 0.005), 3).tolist())   # world i gets size i modulo 7
MASS_RANGE = (0.120, 0.250)              # kg
PAD_FRICTION_RANGE = (0.8, 1.2)          # apple on the rubber finger pads (D28)
ROBUST_PAD_FRICTION_RANGE = (0.6, 1.3)   # M18
GROUND_FRICTION_RANGE = (0.3, 0.8)
ROLLING_FRICTION_RANGE = (0.0, 0.008)    # m, resistance of grass to a rolling apple; Gazebo has none
TORSIONAL_FRICTION_RANGE = (0.001, 0.005)

BUMPS = 6                                # low spherical caps per world: uneven ground
BUMP_RADIUS = 0.12
BUMP_HEIGHT_RANGE = (0.0, 0.008)

STOWED = tuple(FOLDED.tolist())         # behind the bumper, 2 cm above the apples (D35)
STOWED_TOLERANCE = 0.10                  # rad, each arm joint

EFFORT_LIMIT = 2.94                      # N m, stall torque of the 12 V servos (3.35 in the asset)
# Largest offset between commanded and measured position. It sets the top speed, about 0.9, 1.2, 1.4, 0.8, 1.1 and
# 0.5 rad/s (the 0.033 of the tutorial gives 0.25 rad/s, and the elbow does not move), and the grip: 2.0 N m.
ACTION_SCALE = {'shoulder_pan': 0.100, 'shoulder_lift': 0.080, 'elbow_flex': 0.150, 'wrist_flex': 0.100,
                'wrist_roll': 0.100, 'gripper': 0.030}

# Crate (D35), in its own frame: an apple counts as inside when its centre is between these corners, and not in the notch of the arm.
CRATE_INNER = ((-TRAY[3] + 0.006, -0.244, 0.010), (-0.006, 0.244, 0.010 + TRAY[6]))
NOTCH = (-TRAY[4], TRAY[5])              # x above, y above: no crate there
GENTLE_GAP = 0.05                        # m, between the floor and the apple: released higher, it lands hard and bruises
OTHERS = 9                               # apples already in the crate, at most
PILE_COUNT = 60                          # different fillings per apple size: 6 of each number of apples
LIFTED_HEIGHT = 0.10                     # m, apple centre above the ground
OUT_OF_THE_WAY = (0.0, 0.0, -1.0)       # apples the crate of this world does not have
# Where the robot starts the policy after looking at the apple with its wrist camera (scripts/r3_look_poses.py): zone centre, joints
LOOKS = [(look['centre'], look['pose']) for look in json.loads(
    (Path(__file__).parents[3] / 'src/applepic_skills/config/look.json').read_text())['looks']]
PHASES = ('stowed', 'reach', 'grasp', 'lift', 'carry', 'release', 'fold')

# The arm asset points to its own -y; on this robot it is turned to the right, which is -y too: no rotation.
_PAN = (0.0207909, -0.0230745)           # pan axis in the frame of the asset, checked by the tests
ARM_ORIGIN = (CHOSEN.arm[0] - _PAN[0], CHOSEN.arm[1] - _PAN[1], CHOSEN.arm[2] - so101.BASE_BOTTOM_Z)
ARM_QUATERNION = (0.0, 0.0, 0.0, 1.0)    # x, y, z, w

 


def rest_height(xy, radius, bumps, xp=np):
    """Height of the centre of a sphere resting at `xy` (..., 2) on flat ground with caps `bumps` (..., n, 3).

    `bumps` holds x, y and height; a cap is the top of a sphere of radius `BUMP_RADIUS`. `xp` is numpy or torch.
    """
    offset = xy[..., None, :] - bumps[..., :2]
    reach = BUMP_RADIUS + radius[..., None]
    under = reach**2 - (offset**2).sum(-1)
    on_cap = bumps[..., 2] - BUMP_RADIUS + xp.sqrt(xp.where(under > 0, under, 0 * under))
    on_cap = xp.where(under > 0, on_cap, 0 * under)
    highest = on_cap.max(-1) if xp is np else on_cap.amax(-1)
    return xp.maximum(highest, radius)


def crate_frame(points, xp=np):
    """Points (..., 3) of the robot frame in the frame of the tilted crate. `xp` is numpy or torch."""
    if xp is np:
        return (points - CRATE_ORIGIN) @ CRATE_TURN
    return (points - points.new_tensor(CRATE_ORIGIN)) @ points.new_tensor(CRATE_TURN)


def in_crate(points, xp=np):
    """Whether each point (..., 3) of the robot frame is inside the crate, below the top of its high walls."""
    local = crate_frame(points, xp)
    (x0, y0, z0), (x1, y1, z1) = CRATE_INNER
    x, y, z = local[..., 0], local[..., 1], local[..., 2]
    notch = (x > NOTCH[0]) & (y > NOTCH[1])
    return (x > x0) & (x < x1) & (y > y0) & (y < y1) & (z > z0) & (z < z1) & ~notch


def filling(seed, size, pile):
    """Apples already in the crate (`OTHERS`, 4: x, y, z, diameter) and drop point, for one apple size and one pile number.

    Seed 0 is for training; the other seeds use other fillings, that training never sees.
    """
    library = PILES if seed else TRAINING_PILES
    count = pile % (OTHERS + 1)
    rng = np.random.default_rng([seed, size, pile])
    crate = library[int(rng.integers(len(library)))]
    others = np.tile(np.array([*OUT_OF_THE_WAY, 0.06]), (OTHERS, 1))
    others[:count] = np.array(crate, float)[:count]          # in the order they were put down
    drop, _ = drop_point(DIAMETERS[size], others[:count], rng)
    return others, drop
