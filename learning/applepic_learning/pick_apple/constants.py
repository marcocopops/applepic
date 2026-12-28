"""Numbers of the apple task that the environment, the reset generator and the tests share. No simulator import."""

from pathlib import Path

import numpy as np

from ..mount import ARM_MOUNT, BASKET, PICK_ZONE

RESETS = Path(__file__).parents[2] / 'logs' / 'm17_resets.pt'   # written by scripts/m17_resets.py

DIAMETERS = tuple(np.round(np.arange(0.060, 0.0901, 0.005), 3).tolist())   # world i gets size i modulo 7
MASS_RANGE = (0.120, 0.250)              # kg
PAD_FRICTION_RANGE = (0.8, 1.2)          # apple on the rubber finger pads (D28)
ROBUST_PAD_FRICTION_RANGE = (0.6, 1.3)   # M18
GROUND_FRICTION_RANGE = (0.3, 0.8)
ROLLING_FRICTION_RANGE = (0.002, 0.008)  # m, resistance of grass to a rolling apple
TORSIONAL_FRICTION_RANGE = (0.001, 0.005)

BUMPS = 6                                # low spherical caps per world: uneven ground
BUMP_RADIUS = 0.12
BUMP_HEIGHT_RANGE = (0.0, 0.008)

STOWED = tuple(np.radians([-104.0, -12.3, -76.3, -14.7, 0.0, 0.0]).tolist())   # M16 pose, 3 degrees off the pan stop
STOWED_TOLERANCE = 0.15                  # rad, each arm joint

EFFORT_LIMIT = 2.94                      # N m, stall torque of the 12 V servos (3.35 in the asset)
# Largest offset between commanded and measured position. It sets the top speed, about 0.9, 1.2, 1.4, 0.8, 1.1 and
# 0.5 rad/s (the 0.033 of the tutorial gives 0.25 rad/s, and the elbow does not move), and the grip: 2.0 N m.
ACTION_SCALE = {'shoulder_pan': 0.100, 'shoulder_lift': 0.080, 'elbow_flex': 0.150, 'wrist_flex': 0.100,
                'wrist_roll': 0.100, 'gripper': 0.030}

WALL = 0.005                             # m, basket walls and floor
BASKET_INNER = ((BASKET[0][0] + WALL, BASKET[0][1] + WALL, BASKET[0][2] + WALL),
                (BASKET[1][0] - WALL, BASKET[1][1] - WALL, BASKET[1][2]))
DROP_POINT = (0.17, 0.11, 0.39)          # apple centre above the basket when it is released (M16)
GENTLE_HEIGHT = 0.40                     # m, apple centre: released higher, it lands hard and bruises
LIFTED_HEIGHT = 0.10                     # m, apple centre above the ground
PHASES = ('stowed', 'reach', 'grasp', 'lift', 'carry', 'release', 'fold')

ARM_ORIGIN = tuple(float(v) for v in ARM_MOUNT.origin)

__all__ = [name for name in dir() if name.isupper()] + ['PICK_ZONE', 'BASKET']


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
