"""The carpet of apples of the depot, and the drive of the robot around it, with a robot that moves as asked."""
import math

import pytest

from applepic_mission.depot import Carpet, DepotRun

DT = 0.1
FRONT, WHEELS = 0.18, 0.305         # m, bumper ahead of the axle, outside of the wheels


def drive(run, pose, arm, seconds=200.0):
    """Runs until it is done; `arm(request)` -> (used, left). Returns every pose with the state of the carpet."""
    now, way = 0.0, []
    while not run.done and now < seconds:
        v, w = run.step(pose, now)
        pose = (pose[0] + v * DT * math.cos(pose[2]), pose[1] + v * DT * math.sin(pose[2]), pose[2] + w * DT)
        way.append((pose, len(run.carpet.laid)))
        if run.request:
            run.on_arm_done(*arm(run.request))
        now += DT
    assert run.done
    return way


def test_three_trips_make_one_carpet_and_no_wheel_touches_it():
    depot, heading = (3.0, -1.0), 0.7
    carpet = Carpet()
    for trip in range(3):
        left = [10]

        def arm(request):
            used = list(range(min(left[0], len(request['spots']))))
            assert all(0.24 < x < 0.41 and -0.12 < y < 0.16 for x, y in request['spots'])          # where the arm works
            left[0] -= len(used)
            return used, left[0]
        run = DepotRun(depot, heading, carpet, in_crate=10)
        way = drive(run, (*run.to_map(2.4, 0.4), heading + 2.5), arm)
        assert run.moved == 10 and run.left == 0 and run.stopped <= 3
        for pose, count in way:
            x, y, turn = run.from_map(pose)
            for px, py in carpet.laid[:count]:
                ahead = math.cos(turn) * (x - px) + math.sin(turn) * (y - py)
                assert ahead > FRONT + 0.03
        assert run.from_map(pose)[0] == pytest.approx(1.85, abs=0.02)
    assert len(carpet.laid) == 30
    assert min(math.dist(a, b) for i, a in enumerate(carpet.laid) for b in carpet.laid[:i]) > 0.10
    assert all(abs(x) < 0.75 - 0.045 and abs(y) < 0.45 - 0.045 for x, y in carpet.laid)


def test_leaves_when_the_arm_cannot_go_on():
    run = DepotRun((0, 0), 0.0, Carpet(), in_crate=10)
    drive(run, (2.0, 0.0, 3.0), lambda request: ([], 4))
    assert run.moved == 0 and run.left == 4 and run.stopped == 1


def test_full_depot():
    carpet = Carpet()
    carpet.used = {(r, k) for r in range(12) for k in range(3)}
    run = DepotRun((0, 0), 0.0, carpet, in_crate=3)
    drive(run, (2.0, 0.0, 3.0), lambda request: pytest.fail('nowhere to put an apple'))
    assert run.message == 'no room left at the depot'
