from applepic_skills.grip import Grip


def held():
    grip = Grip()
    grip.touch('fixed', 'apple_1', 1.00)
    grip.touch('moving', 'apple_1', 1.02)
    assert grip.update(1.02, squeezing=True) == ('attach', 'apple_1')
    return grip


def test_one_finger_is_not_enough():
    grip = Grip()
    for k in range(10):
        grip.touch('fixed', 'apple_1', 0.01 * k)
        grip.touch('moving', 'apple_2', 0.01 * k)
        assert grip.update(0.01 * k, squeezing=True) is None


def test_contacts_at_different_times_do_not_count():
    grip = Grip()
    grip.touch('fixed', 'apple_1', 1.00)
    grip.touch('moving', 'apple_1', 1.05)
    assert grip.update(1.05, squeezing=True) is None


def test_touching_without_squeezing_does_not_hold():
    grip = Grip()
    grip.touch('fixed', 'apple_1', 1.0)
    grip.touch('moving', 'apple_1', 1.0)
    assert grip.update(1.0, squeezing=False) is None


def test_apple_falls_when_the_jaw_stops_squeezing():
    grip = held()
    for k in range(3, 13):
        grip.touch('moving', 'apple_1', 1 + 0.01 * k)
        change = grip.update(1 + 0.01 * k, squeezing=k < 5)
        if change:
            break
    assert change == ('detach', 'apple_1') and k in (9, 10)      # last squeeze at 1.04, plus 0.05
    assert grip.update(1.11, squeezing=False) is None and grip.apple is None


def test_apple_falls_when_the_moving_finger_leaves_it():
    grip = held()
    assert grip.update(1.10, squeezing=True) is None
    assert grip.update(1.14, squeezing=True) == ('detach', 'apple_1')
