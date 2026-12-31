import math

import pytest

from applepic_mission.bumps import BumpEscape, BumpParams, TreeTour

TREES = [(4.0, 4.0)]


def make_escape(**kw):
    return BumpEscape(BumpParams(**kw), TREES, turn_rate=0.6)


def test_escape_goes_back_then_forward_then_pivots_until_free():
    b = make_escape(escape_time=1.0)
    b.on_bump(0.0)
    assert b.touching(0.1) and not b.touching(1.0)
    b.start((0.0, 0.0, 0.0), 0.3, 0.0)
    assert b.step((0.0, 0.0, 0.0), 0.0) == (-0.2, 0.0)
    b.on_bump(1.0)
    assert b.step((-0.2, 0.0, 0.0), 1.0) == (0.2, 0.0)
    b.on_bump(2.0)
    assert b.step((0.0, 0.0, 0.0), 2.0) == (0.0, 0.6)
    assert b.active and b.step((0.0, 0.0, 0.6), 3.0) is None and not b.active


@pytest.mark.parametrize('end', [(-0.05, 0.0, 0.0), (-0.18, 0.05, 0.5)])       # hardly moved; swung around the trunk
def test_escape_that_did_not_go_straight_tries_the_other_way(end):
    """The bumper is quiet, but a trunk behind a wheel holds the robot (D46)."""
    b = make_escape(escape_time=1.0)
    b.start((0.0, 0.0, 0.0), 0.3, 0.0)
    assert b.step(end, 1.0) == (0.2, 0.0)
    c, s = math.cos(end[2]), math.sin(end[2])
    assert b.step((end[0] + 0.2 * c, end[1] + 0.2 * s, end[2]), 2.0) is None


def test_edge_hit_is_remembered_once_and_blocks_the_ground_around_it():
    b = make_escape()
    assert b.start((0.0, 0.0, math.pi / 2), 0.3, 0.0)
    assert b.hit == pytest.approx((0.0, 0.18)) and len(b.obstacles) == 3
    assert b.where() == ' at (0.00, 0.18)'
    assert b.blocked((0.0, 0.8, 0.0)) and not b.blocked((0.0, 1.0))
    assert not b.start((0.0, 0.0, math.pi / 2), 0.3, 5.0) and len(b.obstacles) == 3


def test_only_an_unknown_obstacle_is_worth_a_retry_and_only_once():
    b = make_escape()
    b.start((3.5, 4.0, 0.0), 0.3, 0.0)      # the trunk
    assert b.obstacles == [] and b.where() == '' and not b.retry(7)
    b.start((0.0, 0.0, 0.0), 0.0, 0.0)      # pivoting: contact point unknown
    assert b.obstacles == [] and not b.retry(7)
    b.start((0.0, 0.0, 0.0), 0.3, 0.0)
    assert b.retry(7) and not b.retry(7) and b.retry((0, 7))


def test_tour_brings_back_put_off_trees_once_after_the_last_one():
    t = TreeTour(3)
    assert t.try_later() and t.advance() and t.tree == 1
    assert t.advance() and t.tree == 2
    assert t.advance() and t.tree == 0      # back to the tree put off
    assert not t.try_later()
    assert not t.advance() and t.tree == 2
    t.restart()
    assert t.tree == 0 and t.try_later()
