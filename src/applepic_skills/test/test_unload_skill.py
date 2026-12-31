"""The emptying of the crate with a perfect arm, a crate that is a list, and a planner that always finds the same way."""
import numpy as np
import pytest

from applepic_skills.unload_skill import FRONT, Unloader, Weight

DT = 1 / 120
FOLDED, LOOKS = np.zeros(6), [np.full(6, 0.1 * k + 0.1) for k in range(4)]
NUMBERS = {'joint_position': np.zeros((6, 3)), 'joint_rotation': [np.eye(3)] * 6, 'stiffness': np.full(6, 40.0), 'mass': np.zeros(7), 'com': np.zeros((7, 3))}


class Now:
    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class Bench:
    """`holds`: for each try, whether the apple stays in the gripper."""

    def __init__(self, apples, holds=(), seen=None):
        self.apples, self.holds, self.seen = [[0.1 * k, 0.0, 0.2, 0.04] for k in range(apples)], list(holds), seen
        self.looks = self.asked = 0
        self.joints, self.held, self.grasp = FOLDED.copy(), None, None
        self.skill = Unloader(Weight(NUMBERS), FOLDED, LOOKS, self.plan, self.see, lambda q: np.array([q[0], 0.0, 0.3]))

    def see(self, shots, correction):
        self.looks += 1
        apples = self.apples if self.seen is None else self.seen(self.apples, len(shots))
        return Now((np.array(apples).reshape(-1, 4), np.zeros(6) if correction is None else correction))

    def plan(self, **request):
        self.asked += 1
        q = np.array([0.0, 0.3, 0, 0, 0, 1.0])
        self.taking = request['apples'][0]
        return Now({'index': 0, 'room': 0.007, 'go': [request['start'], q.tolist()], 'down': (q + [0, .1, 0, 0, 0, 0]).tolist(), 'up': q.tolist(),
                    'carry': [q.tolist(), [0.5, 0.3, 0, 0, 0, 0.9]], 'spot': 0, 'lower': [0.5, 0.4, 0, 0, 0, 0.9], 'open': [0.5, 0.4, 0, 0, 0, 1.0],
                    'away': [0.5, 0.3, 0, 0, 0, 1.0], 'home': [[0.5, 0.3, 0, 0, 0, 1.0], request['folded']]})

    def run(self, spots=12, **options):
        self.skill.start([(0.38 - 0.115 * (k // 3), 0.1 * (k % 3)) for k in range(spots)], **options)
        now, tries = 0.0, 0
        while not self.skill.finished:
            now += DT
            closing = self.skill.phase == 'reach' and abs(self.joints[1] - 0.4) < 0.01
            if self.held is None and closing and self.joints[5] < 0.9 and self.apples:
                self.held, self.stays = self.apples[0], self.holds[tries] if tries < len(self.holds) else True
                tries += 1
            if self.held is not None and (self.skill.phase == 'carry' and not self.stays and self.joints[0] > FRONT + 0.05):
                self.apples.remove(self.held)
                self.held = None
            if self.held is not None and self.skill.phase == 'lay' and self.joints[5] > 0.95:
                self.apples.remove(self.held)
                self.held = None
            order = self.skill.step(now, self.joints, self.held is not None)
            self.joints = order.copy()
            if self.held is not None:
                self.joints[5] = max(self.joints[5], 0.85)
            if self.skill.wanted is not None:
                self.skill.add_picture(now, np.zeros((2, 2, 3), np.uint8))
            assert now < 2000
        return self.skill


def test_every_apple_goes_to_its_own_place():
    skill = Bench(10).run(in_crate=10)
    assert skill.message == 'crate empty' and skill.left == skill.dropped == 0
    assert sorted(skill.used) == list(range(10))
    assert np.allclose(skill.target, FOLDED)


def test_stops_when_there_is_no_place_left():
    skill = Bench(10).run(spots=6, in_crate=10)
    assert skill.message == 'no place left' and len(skill.used) == 6 and skill.left == 4


def test_last_place_out_of_reach_means_that_the_robot_has_to_move():
    bench = Bench(10)
    plan = bench.skill.plan
    bench.skill.plan = lambda **request: plan(**request) if len(bench.skill.used) < 5 else Now(None)
    skill = bench.run(spots=6, in_crate=10)
    assert skill.message == 'no place left' and len(skill.used) == 5 and skill.left == 5


def test_apple_lost_outside_is_counted_and_avoided():
    skill = Bench(3, holds=[False]).run(in_crate=3)
    assert skill.message == 'crate empty' and skill.dropped == 1 and len(skill.used) == 2
    assert len(skill.laid) == 3


def test_empty_only_after_all_the_pictures():
    """With two pictures the last apple hides: the arm takes the four before it says that the crate is empty."""
    bench = Bench(2, seen=lambda apples, shots: apples if shots == 4 or len(apples) > 1 else [])
    skill = bench.run()
    assert skill.message == 'crate empty' and len(skill.used) == 2


def test_gives_up_an_apple_out_of_reach():
    bench = Bench(1)
    bench.skill.plan = lambda **request: Now(None)
    skill = bench.run(in_crate=1)
    assert skill.message == '1 apples cannot be taken' and skill.left == 1 and not skill.used
    assert np.allclose(skill.target, FOLDED)


def test_weight_bends_the_joints_as_in_the_study():
    """One link of 1 kg, 0.2 m from a joint that turns about y."""
    turn = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
    numbers = {**NUMBERS, 'joint_rotation': [turn, *[np.eye(3)] * 5], 'mass': [0, 1.0, 0, 0, 0, 0, 0], 'com': np.array([[0, 0, 0], [0.2, 0, 0], *[[0, 0, 0]] * 5])}
    assert Weight(numbers).bending(np.zeros(6))[0] == pytest.approx(9.81 * 0.2 / 40)
