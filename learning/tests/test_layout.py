"""Geometry and balance of the prototype layouts (no simulator, no arm asset)."""

from dataclasses import replace
from pathlib import Path
import sys

import numpy as np

from applepic_learning import layout

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from robot_layout import CHOSEN, LAYOUTS  # noqa: E402


def test_seats_are_apart_and_inside_the_crate():
    for item in LAYOUTS[:-1]:            # the drafts: the apples roll in the crate of `CHOSEN`
        seats = item.seats()
        gaps = np.linalg.norm(seats[:, None] - seats[None], axis=-1) + 10 * np.eye(len(seats))
        assert gaps.min() > layout.PITCH - 1e-6
        assert len(seats) >= 10
        half = layout.LARGEST / 2 + layout.WALL
        assert all(any(c[0] + half <= x <= c[1] - half and c[2] + half <= y <= c[3] - half for c in item.crates)
                   for x, y, _ in seats)


def test_crate_box():
    boxes = layout.crate_boxes(0.0, 0.3, -0.2, 0.2, 0.15, 0.04)
    assert np.isclose(max(high[2] for _, high in boxes), 0.20)
    assert replace(LAYOUTS[0], wall=0.09).rim > LAYOUTS[0].rim


def test_apples_rest_in_the_tilted_crate():
    assert len(CHOSEN.seats()) == 10
    for x, y, z in CHOSEN.seats():
        assert -0.235 < x < 0.150 and abs(y) < 0.25
        assert CHOSEN.tray[2] < z < CHOSEN.rim      # none on top of the others for these ten


def test_wheels_and_motors_fit_under_the_crate():
    radius, motor = CHOSEN.wheel[0], 0.021
    assert radius + motor < CHOSEN.crate_z                 # motor below the crate floor
    assert radius - motor > layout.LARGEST                 # apples pass below the motor
    assert 2 * CHOSEN.caster[2] < CHOSEN.cabin_z


def test_balance():
    x, y = CHOSEN.arm[:2]
    empty = layout.balance(CHOSEN, 0.0)
    assert 0.5 < empty['drive_share'] < 1.0
    ahead = layout.balance(CHOSEN, 2.5, (x + 0.33, y, 0.25))
    assert ahead['centre'][0] > empty['centre'][0] and ahead['mass'] > empty['mass']
    assert ahead['tilt_deg'] > 25
    # The axle further back than the load: the robot falls on its nose.
    back = replace(CHOSEN, wheel=CHOSEN.wheel, caster=(-0.7, 0.0, 0.06), arm=(0.6, 0.11, 0.155), crates=((0.2, 0.5, -0.25, 0.25),))
    assert layout.balance(back, 2.5, (0.93, 0.11, 0.25))['margin'] < 0
