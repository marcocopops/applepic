import json
import math
import os

import pytest

from applepic_mission.arm_pick import ArmParams
from applepic_mission.approach import ApproachParams, approach_command, approach_stop, pick_error


def _simulate(x, y, yaw, tx, ty, params=ApproachParams(), dt=0.05, steps=2000):
    for _ in range(steps):
        lin, ang, reached = approach_command(x, y, yaw, tx, ty, params)
        if reached:
            return x, y, yaw, True
        x += lin * math.cos(yaw) * dt
        y += lin * math.sin(yaw) * dt
        yaw += ang * dt
    return x, y, yaw, False


@pytest.mark.parametrize('target', [(2.0, 0.0), (0.5, 1.5), (-1.0, -0.8), (0.3, 0.3), (0.6, 0.05),
                                    (0.0, 0.3), (-0.3, -0.1), (0.1, 0.0)])
def test_target_ends_in_the_pick_zone(target):
    p = ApproachParams()
    x, y, yaw, reached = _simulate(0.0, 0.0, 0.0, *target, p)
    assert reached
    assert pick_error(x, y, yaw, *target, p) < p.tolerance


def test_overshoot_backs_up():
    p = ApproachParams()
    # On the left at the right distance from the axis, but only 0.25 m ahead.
    lin, ang, reached = approach_command(0.0, 0.0, 0.0, 0.25, p.left, p)
    assert not reached and lin < 0.0


CASTER_X = -0.39   # m, rear caster (URDF caster_x)


@pytest.mark.parametrize('target', [(0.1, 0.3), (0.3, -0.25), (-0.25, 0.2), (0.0, -0.35)])
def test_target_beside_chassis_is_left_before_turning(target):
    # Turning in place toward an apple beside the base would run the rear caster over it.
    p = ApproachParams()
    lin, ang, reached = approach_command(0.0, 0.0, 0.0, *target, p)
    assert not reached and ang == 0.0 and lin != 0.0
    x, y, yaw = 0.0, 0.0, 0.0
    closest = math.inf
    for _ in range(2000):
        lin, ang, reached = approach_command(x, y, yaw, *target, p)
        if reached:
            break
        x += lin * math.cos(yaw) * 0.05
        y += lin * math.sin(yaw) * 0.05
        yaw += ang * 0.05
        closest = min(closest, math.dist((x + CASTER_X * math.cos(yaw),
                                          y + CASTER_X * math.sin(yaw)), target))
    assert reached
    assert closest > 0.10   # the caster (r 6 cm) never touches the apple (r 4 cm)


def test_stop_is_where_the_approach_ends():
    p = ApproachParams()
    for target in ((2.0, 0.0), (0.5, 1.5), (-1.0, -0.8)):
        x, y, _, _ = _simulate(0.0, 0.0, 0.0, *target, p)
        assert math.dist(approach_stop((0.0, 0.0), target, p), (x, y)) < 0.05
    assert approach_stop((0.0, 0.0), (0.04, 0.0), p) is None


def test_pick_place_is_well_inside_the_zone_the_policy_knows():
    path = os.path.join(os.path.dirname(__file__), *['..'] * 3, 'learning', 'policies', 'pick_crate.json')
    with open(path) as f:
        zone = json.load(f)['pick_zone']
    p = ApproachParams()
    margin = ArmParams().reach_margin
    assert all(low + margin <= place <= high - margin for (low, high), place in zip(zone, (p.ahead, p.left)))
