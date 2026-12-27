"""ApplePic base as boxes, from `applepic.urdf.xacro`. Robot frame: x forward, y left, z up, origin on the ground."""

import numpy as np

FRONT_X = 0.40        # m, front face of the chassis
BOTTOM_Z, TOP_Z = 0.10, 0.25
BOXES = {             # name: (lower corner, upper corner)
    'chassis': ((-0.20, -0.225, BOTTOM_Z), (FRONT_X, 0.225, TOP_Z)),
    'bumper': ((-0.20, -0.305, 0.155), (FRONT_X, 0.305, 0.195)),
    'mast': ((0.305, -0.015, TOP_Z), (0.335, 0.015, 0.50)),
    'camera': ((0.32, -0.045, 0.47), (0.38, 0.045, 0.53)),
}
APPLE_CLEARANCE = 0.10  # m, nothing below this height ahead of the wheels: the robot drives over apples


def inside_boxes(points, margin=0.0, names=tuple(BOXES)):
    """Whether each point (..., 3) is inside one of the boxes grown by `margin`."""
    points = np.asarray(points)
    hit = np.zeros(points.shape[:-1], bool)
    for name in names:
        low, high = (np.array(corner) for corner in BOXES[name])
        hit |= ((points > low - margin) & (points < high + margin)).all(-1)
    return hit
