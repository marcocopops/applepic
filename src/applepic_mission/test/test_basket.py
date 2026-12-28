from types import SimpleNamespace as Obj

from applepic_mission.basket import Basket, to_frame
import pytest

BOX = ((0.0, -0.2, 0.25), (0.3, 0.2, 0.37))


def test_apple_counts_once_it_stays_in_the_basket():
    b = Basket(*BOX, capacity=2, settle=0.3)
    apples = {'a': (0.1, 0.0, 0.30), 'on_the_ground': (0.1, 0.0, 0.04)}
    assert b.update(apples, 1.0) == [] and b.count == 0        # falling through is not enough
    assert b.update(apples, 1.4) == ['a'] and b.count == 1 and not b.full
    assert b.update(apples, 1.5) == []
    b.update({**apples, 'b': (0.2, 0.1, 0.30)}, 1.6)
    assert b.update({**apples, 'b': (0.2, 0.1, 0.30)}, 2.0) == ['b'] and b.full


def test_apple_that_falls_out_is_not_unloaded():
    b = Basket(*BOX, settle=0.0)
    b.update({'a': (0.1, 0.0, 0.3), 'b': (0.2, 0.0, 0.3)}, 0.0)
    b.update({'a': (0.1, 0.0, 0.3), 'b': (0.5, 0.0, 0.3)}, 1.0)
    assert b.unload() == ['a'] and b.count == 0
    assert b.update({'a': (0.1, 0.0, 0.3)}, 2.0) == [] and b.count == 0      # gz has not removed it yet


def test_basket_rejects_bad_capacity():
    with pytest.raises(ValueError):
        Basket(*BOX, capacity=0)


def test_poses_are_seen_from_the_robot():
    half = 0.5 ** 0.5            # turned left by 90 degrees
    robot = Obj(position=Obj(x=1.0, y=2.0, z=0.0), orientation=Obj(w=half, x=0.0, y=0.0, z=half))
    assert to_frame(robot, Obj(x=1.0, y=2.5, z=0.3)) == pytest.approx((0.5, 0.0, 0.3))
