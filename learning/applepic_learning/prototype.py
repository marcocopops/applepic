"""The robot to build (D34, D35) in numbers, and where the arm lets an apple go in its crate. No simulator import.

Robot frame: x forward from the drive axle, y left, z up, origin on the ground. Same values as `applepic.urdf.xacro`.
"""

import json
from pathlib import Path

import numpy as np

from . import layout
from .layout import Layout

# Wooden frame of the chosen robot: two rails, the arm plate, the bumper that a trunk meets before the arm, the motors.
FRAME = (*(((-0.44, s * 0.11 - 0.015, 0.12), (0.16, s * 0.11 + 0.015, 0.15)) for s in (1, -1)),
         ((0.065, 0.03, 0.145), (0.16, 0.19, 0.155)), ((0.16, -0.305, 0.12), (0.18, 0.305, 0.15)),
         ((-0.02, 0.155, 0.106), (0.02, 0.255, 0.144)), ((-0.02, -0.255, 0.106), (0.02, -0.155, 0.144)),
         ((-0.25, -0.02, 0.63), (-0.08, 0.02, 0.67)))       # last: boom of the head camera
# Crate (D35): nose down 5 degrees, front edge, height, then the boards (length, part beside the arm, its left side, walls,
# and the boards across the corners). The foam on the walls is not an obstacle: a finger pushes it in.
TRAY = (5.0, 0.150, 0.150, 0.3865, 0.0853, 0.028, 0.10, 0.07,
        ((-0.0853, 0.022, -0.265, 0.244, 0.10), (-0.055, -0.244, 0.0, -0.19, 0.07), (0.0, -0.03, -0.055, 0.022, 0.07)))
# Ten apples at rest in the crate, twelve times (scripts/check_crate.py --save): x, y, z, diameter
PILES = json.loads((Path(__file__).parent / 'crate_apples.json').read_text())
# Folded arm of the robot to build, found by `view` with --fold, then copied in so101.xacro
FOLDED = np.array([-1.7959, -1.2933, -1.2654, -1.1502, 0.0942, 0.0])
HEAD_X = -0.31            # m, middle of the head
FOLD_MARGIN = 0.02        # m, between the folded arm and the rest: the robot shakes while driving
CHOSEN = Layout('chosen', arm=(0.12, 0.11, 0.155), yaw=-90, crates=((-0.235, 0.150, -0.25, 0.25),), crate_z=0.15, wall=0.10,
                cabin=(-0.44, -0.24), cabin_z=0.15, wheel=(0.125, 0.28), caster=(-0.39, 0.0, 0.06),
                camera=(-0.10, 0.0, 0.65), battery=3.7, frame=FRAME, tray=TRAY,
                apples=tuple(tuple(a[:3]) for a in PILES[0]))
HEAD = ((HEAD_X - 0.06, -0.06, 0.36), (HEAD_X + 0.06, 0.06, 0.67))
BOOM = FRAME[-1]
PICK_ZONE = ((0.22, 0.42), (-0.05, 0.15))      # apple centre on the ground
# Same as PILES, 36 other fillings: training sees only these, evaluations only PILES.
TRAINING_PILES = json.loads((Path(__file__).parent / 'training_apples.json').read_text())

# Crate frame: origin at the front edge of the underside, x forward along the floor, z normal to it.
CRATE_ORIGIN = np.array([TRAY[1], 0.0, TRAY[2]])
_C, _S = np.cos(np.radians(TRAY[0])), np.sin(np.radians(TRAY[0]))
CRATE_TURN = np.array([[_C, 0.0, _S], [0.0, 1.0, 0.0], [-_S, 0.0, _C]])      # crate to robot
PANELS = layout.tray_panels(*TRAY[3:])         # (lower, upper corner), crate frame
GUIDES = layout.tray_guides(*TRAY[3:])         # (middle, rotation, half size), crate frame

# Where the gripper, nearly vertical, can let go of apples of 6 and 9 cm: scripts/robot_layout.py geometry, checked every 3 cm.
DROP_GAP = 0.03                                # m, between the floor and the apple when it is released
_ROWS = {0.17: (-0.14, -0.11), 0.14: (-0.14, -0.08), 0.11: (-0.14, -0.08), 0.08: (-0.14, -0.05), 0.05: (-0.14, -0.02),
         0.02: (-0.14, 0.01), -0.01: (-0.14, 0.04), -0.04: (-0.11, 0.07), -0.07: (-0.08, 0.07), -0.10: (-0.08, 0.07),
         -0.13: (-0.05, 0.07), -0.16: (-0.02, 0.07)}
DROP_SPOTS = np.array([(x, y) for y, (a, b) in _ROWS.items() for x in np.arange(a, b + 0.01, 0.03)]).round(3)
# Same for a robot that only counts its apples (scripts/check_drop_order.py --learn): the back of the crate, which empties by itself.
DROP_ORDER = (*[(-0.14, 0.17)] * 5, *[(-0.14, -0.01)] * 2, (-0.14, 0.02), (-0.14, 0.17), (-0.14, 0.05))
ROOM = 0.03                                    # m, wanted between the released apple and the others: a finger


def floor_height(x, tan=_S / _C):
    """Height of the top of the crate floor below a point, robot frame."""
    return TRAY[2] + layout.FLOOR / _C + tan * (TRAY[1] - x)


def drop_point(diameter, others, rng=None):
    """Centre of the apple when the gripper opens, and the room around it. `others`: x, y, z, diameter of the apples of the crate.

    The spot with the most room; with `rng`, any spot with enough of it.
    """
    room = np.full(len(DROP_SPOTS), 1.0)
    for x, y, _, other in others:
        room = np.minimum(room, np.hypot(*(DROP_SPOTS - (x, y)).T) - (other + diameter) / 2)
    best = int(room.argmax())
    if rng is not None and (room > ROOM).any():
        best = int(rng.choice(np.flatnonzero(room > ROOM)))
    x, y = DROP_SPOTS[best]
    return np.array([x, y, floor_height(x) + DROP_GAP + diameter / 2]), float(room[best])
