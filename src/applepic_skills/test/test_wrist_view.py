"""Pictures of spheres drawn ray by ray, seen from above like the wrist camera does."""
import numpy as np
import pytest

from applepic_skills.wrist_view import apples_on_ground, nearest

K = (415.3, 415.3, 320.0, 240.0)
ORIGIN = np.array([0.33, 0.10, 0.34])


def camera(tilt, roll=0.4):
    """Optical frame that looks down, leaning by `tilt`."""
    down = np.array([[0.0, -1, 0], [-1, 0, 0], [0, 0, -1]])
    c, s = np.cos(tilt), np.sin(tilt)
    a, b = np.cos(roll), np.sin(roll)
    return down @ np.array([[1, 0, 0], [0, c, -s], [0, s, c]]) @ np.array([[a, -b, 0], [b, a, 0], [0, 0, 1]])


def picture(rotation, spheres):
    v, u = np.mgrid[0:480, 0:640]
    rays = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones_like(u, float)], -1) @ rotation.T
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    image = np.full((480, 640, 3), (60, 160, 70), np.uint8)
    for *centre, radius in spheres:
        to = np.array(centre) - ORIGIN
        image[np.sqrt(np.maximum(to @ to - (rays @ to)**2, 0)) < radius] = (40, 40, 200)
    return image


@pytest.mark.parametrize('radius', [0.03, 0.0375, 0.045])
@pytest.mark.parametrize('place', [(0.33, 0.10), (0.27, 0.05), (0.39, 0.14)])
def test_place_and_size(radius, place):
    rotation = camera(0.15)
    (x, y, z, r), = apples_on_ground(picture(rotation, [(*place, radius, radius)]), K, ORIGIN, rotation)
    assert np.allclose((x, y, z, r), (*place, radius, radius), atol=0.0015)


def test_apple_cut_by_the_fingers():
    rotation = camera(0.0, 0.0)
    spheres = [(0.30, 0.10, 0.04, 0.04)]
    image = picture(rotation, spheres)
    rows = np.flatnonzero((image[:, :, 2] == 200).any(1))
    line = int(rows[0] + 0.6 * len(rows))                    # 40 % of the apple hidden
    (x, y, _, r), = apples_on_ground(image, K, ORIGIN, rotation, fingers=line)
    assert np.allclose((x, y, r), (0.30, 0.10, 0.04), atol=0.004)


def test_apple_behind_blades_of_grass():
    """Blades 6 px wide cut the apple in pieces: it is measured whole, not as its largest piece."""
    rotation, place = camera(0.1), (0.33, 0.10, 0.04, 0.04)
    image = picture(rotation, [place])
    rows, columns = np.nonzero(image[:, :, 2] == 200)
    for part in (0.3, 0.55, 0.8):
        column = int(columns.min() + part * np.ptp(columns))
        image[:, column:column + 6] = (30, 110, 40)
    (x, y, _, r), = apples_on_ground(image, K, ORIGIN, rotation)
    assert np.allclose((x, y, r), (0.33, 0.10, 0.04), atol=0.003)


def test_nearest_apple_only_within_the_gate():
    apples = [(0.30, 0.05, 0.04, 0.04), (0.38, 0.12, 0.04, 0.04)]
    assert nearest(apples, (0.37, 0.10), 0.06) == apples[1]
    assert nearest(apples, (0.20, 0.20), 0.06) is None and nearest([], (0.3, 0.1), 0.06) is None
