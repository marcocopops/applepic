"""Pure geometry of the M16 reach study."""

import numpy as np

from applepic_learning import chassis, reach
from applepic_learning.mount import ARM_MOUNT, BASKET, PICK_ZONE


def test_largest_square():
    ok = np.zeros((8, 9), bool)
    ok[2:6, 3:7] = True
    ok[0, :] = True
    assert reach.largest_square(ok) == (4, 2, 3)
    assert reach.largest_square(np.zeros((3, 3), bool))[0] == 0


def test_inside_boxes():
    points = np.array([[0.0, 0.0, 0.2], [0.0, 0.0, 0.05], [0.41, 0.0, 0.12]])
    assert chassis.inside_boxes(points).tolist() == [True, False, False]
    assert chassis.inside_boxes(points, 0.02).tolist() == [True, False, True]


def test_mount_leaves_room_for_apples_and_the_basket_sits_on_the_chassis():
    assert ARM_MOUNT.z >= chassis.APPLE_CLEARANCE
    low, high = chassis.BOXES['chassis']
    assert BASKET[0][2] == high[2]
    assert all(low[i] <= BASKET[0][i] and BASKET[1][i] <= high[i] for i in (0, 1))
    assert all(high_ - low_ >= 0.20 for low_, high_ in PICK_ZONE)
