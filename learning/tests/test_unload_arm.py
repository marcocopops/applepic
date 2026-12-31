"""Planner that empties the crate (needs the arm asset, CPU only)."""

from pathlib import Path
import sys

import numpy as np
import pytest

from applepic_learning import layout, prototype, reach, so101

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import robot_layout  # noqa: E402
import unload_arm  # noqa: E402


@pytest.fixture(scope='module')
def study():
    study = reach.ReachStudy(so101.load_arm(), step_deg=3.0)
    robot_layout.start(study)
    for size in unload_arm.SIZES:
        unload_arm.POSES[size], unload_arm.GOALS[size] = layout.Poses(study, size + 2 * unload_arm.GAPS[size]), layout.Poses(study, size)
        unload_arm.HIGH[size] = unload_arm.high_poses(unload_arm.Upright(), size)
    return study


def test_the_grasp_keeps_room_around_the_apple(study):
    """The grasp chosen to empty the crate (scripts/unload_arm.py) holds the apple and touches nothing on the way down."""
    crate = prototype.PILES[4]
    found = [unload_arm.search((crate, (), k, 0, 1.0, (0.0, 0.004))) for k in range(10)]
    assert sum(f is not None for f in found) >= 5
    room, index, above, at, _, sunk = max((f for f in found if f is not None), key=lambda f: f[0])
    cell = layout.Cell(study, prototype.CHOSEN)
    others = [a for k, a in enumerate(crate) if k != index]
    line = above + np.linspace(0, 1, 20)[:, None] * (at - above)
    assert room > 0.003
    assert (unload_arm.room(cell, line, np.array(crate[index]), np.array(others)) > 0).all()
    position, rotation = study.arm.forward(at[None])
    middle = cell.world(position[:, 5] + rotation[:, 5] @ (reach.grip_point(crate[index][3]) + (0, 0, sunk)))[0]
    assert np.linalg.norm(middle - crate[index][:3]) < 0.02
    assert above[None].shape == (1, 6) and cell.world(study.arm.forward(above[None])[0][:, 5])[0, 2] > cell.world(position[:, 5])[0, 2] + 0.03


def test_a_deep_grasp_of_a_large_apple_exists_and_the_way_out_stays_upright(study):
    """An apple hangs between two points: it rolls out of the fingers when the gripper leans too much (step 1 of the full mission)."""
    crate = prototype.PILES[0]
    found = [f for k in range(10) if (f := unload_arm.search((crate, (), k, 0, 1.0, (0.006, 0.012))))]
    assert len(found) >= 5
    ways = []
    for _, index, above, _, margins, sunk in found[:5]:
        cell = unload_arm.Upright(crate[index][3])
        cell.sunk, cell.rng, cell.lean = sunk, np.random.default_rng(0), 40
        others = [np.array([*a[:3], a[3] - 2 * unload_arm.PUSH]) for k, a in enumerate(crate) if k != index]
        start = np.append(above[:5], unload_arm.jaw(0.09, True))
        goal = cell.pose(unload_arm.GOALS[0.09], (0.32, -0.17, 0.10), np.degrees(start[5]), others)
        ways.append(unload_arm.over(cell, start, goal, 0.09, others, cell.rng, lambda: False, **margins))
    ways = [w for w in ways if w]
    assert len(ways) >= 4
    for way in ways:
        line = np.concatenate([a + np.linspace(0, 1, 30)[:, None] * (b - a) for a, b in zip(way, way[1:])])
        assert study.arm.forward(line)[1][:, 5, 2, 2].min() > np.cos(np.radians(41))
