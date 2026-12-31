"""The arm goes to the pose, measures the apple while it stands still, or comes back folded."""
import numpy as np

from applepic_skills.look import Look

FOLDED, POSE = np.array([-1.8, -1.3, -1.3, -1.2, 0.1, 0.0]), np.array([-1.5, -0.7, 0.2, 1.6, -1.5, 0.0])


def run(look, apple, until, seconds=12.0, cancel=None, start=FOLDED, away=None):
    """A perfect arm, pictures at 10 Hz. `away`: list of the distances to the pose, filled."""
    position, previous = start.copy(), start.copy()
    for k in range(int(seconds * 125)):
        now = k / 125
        if cancel is not None and now >= cancel:
            look.give_up('canceled')
        target = look.step(position, (position - previous) * 125, now)
        previous, position = position, target
        if away is not None:
            away.append(np.abs(position - POSE).max())
        if k % 12 == 0 and look.wants(now):
            assert np.abs(position - POSE).max() < 0.03          # never measured while moving
            look.add(apple)
        if until(look):
            return now, position
    raise AssertionError('did not end')


def test_measures_the_apple():
    look = Look(FOLDED, POSE)
    end, _ = run(look, (0.3, 0.1, 0.04, 0.04), lambda k: k.measured is not None)
    assert np.allclose(look.measured, (0.3, 0.1, 0.04, 0.04)) and not look.failure and end < 3.5


def test_comes_back_when_the_apple_is_not_there():
    look = Look(FOLDED, POSE)
    _, position = run(look, None, lambda k: k.folded)
    assert look.failure == 'apple not seen' and np.allclose(position, FOLDED, atol=0.03) and look.measured is None


def test_cancel_on_the_way():
    look = Look(FOLDED, POSE)
    end, position = run(look, (0.3, 0.1, 0.04, 0.04), lambda k: k.folded, cancel=1.0)
    assert look.failure == 'canceled' and np.allclose(position, FOLDED, atol=0.03) and end < 4.5


def test_goes_up_before_it_folds_after_a_miss():
    distances = []
    look = Look(FOLDED, POSE, low=True)
    look.give_up('apple missed')
    _, position = run(look, None, lambda k: k.folded, start=np.array([-1.3, 1.1, -0.1, 0.1, -0.3, 0.7]), away=distances)
    assert min(distances) < 0.01 and np.allclose(position, FOLDED, atol=0.03) and look.failure == 'apple missed'


def test_servos_that_bend_do_not_wait_for_ever():
    """The arm stops 0.05 rad beside its target, as real servos do under its weight: it measures, and folds."""
    sag = np.array([0.0, 0.02, 0.05, 0.02, 0.0, 0.0])
    for apple, over in (((0.3, 0.1, 0.04, 0.04), lambda k: k.measured is not None), (None, lambda k: k.folded)):
        look, position, previous = Look(FOLDED, POSE), FOLDED, FOLDED
        for k in range(1500):
            target = look.step(position, (position - previous) * 125, k / 125)
            previous, position = position, target + sag
            if look.wants(k / 125):
                look.add(apple)
            if over(look):
                break
        assert over(look) and k / 125 < 8.0


def test_an_arm_that_trembles_ends_too():
    look = Look(FOLDED, POSE)
    for k in range(4000):
        target = look.step(look.position if k else FOLDED, np.full(6, 0.5), k / 125)
        look.position = target
        if look.folded:
            break
    assert look.folded and look.failure == 'apple not seen' and k / 125 < 25
