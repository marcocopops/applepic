import math

import pytest

from applepic_mission.coverage import (
    CameraParams, CoverageGrid, camera_footprint, point_in_convex)


def in_image(cam, x, y):
    """Image coordinates from -1 to 1 (right, down) of a point of the apple plane, base frame."""
    dx, dz = x - cam.x, cam.plane_z - cam.z
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)
    depth, down = c * dx - s * dz, -s * dx - c * dz
    side = math.tan(cam.hfov / 2)
    return -y / depth / side, down / depth / (side * cam.height / cam.width)


def test_footprint_matches_camera_geometry():
    cam = CameraParams()
    poly = camera_footprint(cam)
    far, (right, left) = poly[:-2], poly[-2:]
    assert all(math.dist(p, (cam.x, 0.0)) == pytest.approx(cam.far) for p in far)
    assert far[0][1] == pytest.approx(-far[-1][1]) and far[0][1] > left[1] > 0
    assert right[0] == left[0] == pytest.approx(cam.near)
    # Both ends of the sides lie on the sides of the part of the image kept.
    for (x, y), side in ((far[0], -1), (left, -1), (far[-1], 1), (right, 1)):
        u, v = in_image(cam, x, y)
        assert u == pytest.approx(side * cam.margin) and abs(v) < cam.margin


def test_ground_below_the_image_is_not_seen():
    cam = CameraParams(near=0.0)
    assert in_image(cam, *camera_footprint(cam)[-1])[1] == pytest.approx(cam.margin)


def test_margin_shrinks_footprint():
    full = camera_footprint(CameraParams(margin=1.0, far=2.6))
    assert all(point_in_convex(full, x, y) for x, y in camera_footprint(CameraParams(near=0.4)))


def test_point_in_convex():
    square = [(1, 1), (1, -1), (-1, -1), (-1, 1)]
    assert point_in_convex(square, 0.5, 0.2)
    assert not point_in_convex(square, 1.5, 0.0)


def test_grid_marks_only_the_cells_in_view():
    grid = CoverageGrid((0.0, 0.0))
    assert grid.fraction == 0.0
    pose = (-2.0, 0.0, 0.0)                    # west of the trunk, facing it
    g = grid.gain(pose)
    assert 0.4 < g < 0.7                       # the camera sees 2.5 m ahead, over 90 degrees
    assert grid.mark(pose) == pytest.approx(g)
    assert grid.gain(pose) == 0.0 and grid.fraction == pytest.approx(g)
    seen = [c for c, s in zip(grid.cells, grid.bearings) if s]
    assert not any(c[0] > 0.0 and abs(c[1]) < 0.1 for c in seen)       # the trunk hides what is behind it
    assert grid.gain((10.0, 10.0, 0.0)) == 0.0  # far away
    assert grid.gain((-2.0, 0.0, math.pi)) == 0.0  # facing away


def test_trunk_hides_cells_behind_it():
    grid = CoverageGrid((0.0, 0.0), r_max=1.7, trunk_radius=0.15)
    pose = (-1.0, 0.0, 0.0)                    # 1 m from the trunk: the far side is in view
    behind = [k for k, (x, y) in enumerate(grid.cells) if x > 0.2 and abs(y) < 0.05]
    beside = [k for k, (x, y) in enumerate(grid.cells) if x > 0.2 and 0.25 < abs(y) < 0.35]
    vis = set(grid.visible(pose))
    assert behind and not vis & set(behind)
    assert vis & set(beside)


def test_four_views_cover_most_of_the_ring():
    grid = CoverageGrid((0.0, 0.0))
    for i in range(4):
        a = 2 * math.pi * i / 4
        grid.mark((2.0 * math.cos(a), 2.0 * math.sin(a), a + math.pi))
    assert grid.fraction > 0.9


def test_two_looks_need_two_directions():
    grid = CoverageGrid((0.0, 0.0), looks=2)
    west, south = (-1.9, 0.0, 0.0), (0.0, -1.9, math.pi / 2)
    g = grid.gain(west)
    assert g > 0.1 and grid.mark(west) == pytest.approx(g) and grid.fraction == pytest.approx(g)
    assert grid.gain(west) == 0.0 and grid.gain((-1.9, 0.1, 0.0)) < 0.01      # the same side again shows nothing new
    assert grid.gain(south) > 0.1
    for k in range(8):
        a = k * math.pi / 4
        grid.mark((1.9 * math.cos(a), 1.9 * math.sin(a), a + math.pi))
    assert 0.9 < grid.fraction <= 1.0
