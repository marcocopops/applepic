import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from applepic_gazebo.apple_shape import apple_mesh, rotation
from applepic_gazebo.orchard import (
    build_manifest, build_world_sdf, generate_apples, generate_grass, generate_lawn, load_config,
    obstacle_clearance, write_assets)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'orchard.yaml')
HARD_CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'orchard_hard.yaml')


@pytest.fixture
def config():
    return load_config(CONFIG)


def test_apples_deterministic(config):
    assert generate_apples(config) == generate_apples(config)
    other = dict(config, seed=config['seed'] + 1)
    assert generate_apples(other) != generate_apples(config)


def test_apples_count_and_ring(config):
    apples = generate_apples(config)
    n_min, n_max = config['apples']['per_tree']
    r_min, r_max = config['apples']['ring']
    for ti, (tx, ty) in enumerate(config['trees']):
        mine = [a for a in apples if a.tree_index == ti]
        assert n_min <= len(mine) <= n_max
        for a in mine:
            assert r_min - 1e-3 <= math.hypot(a.x - tx, a.y - ty) <= r_max + 1e-3


def test_apples_spacing_and_unique_names(config):
    apples = generate_apples(config)
    assert len({a.name for a in apples}) == len(apples)
    for i, a in enumerate(apples):
        for b in apples[i + 1:]:
            assert math.hypot(a.x - b.x, a.y - b.y) >= config['apples']['min_spacing'] - 1e-3


def test_world_sdf_is_valid_xml(config):
    apples = generate_apples(config)
    root = ET.fromstring(build_world_sdf(config, apples))
    world = root.find('world')
    assert world.get('name') == config['world_name']
    names = [m.get('name') for m in world.findall('model')]
    assert 'ground' in names and 'depot' in names
    assert sum(n.startswith('tree_') for n in names) == len(config['trees'])
    assert sum(n.startswith('apple_') for n in names) == len(apples)


def test_manifest_matches(config):
    apples = generate_apples(config)
    manifest = build_manifest(config, apples)
    assert len(manifest['apples']) == len(apples)
    assert manifest['trees'] == [list(t) for t in config['trees']]


def test_impossible_placement_raises(config):
    config['apples']['per_tree'] = [500, 500]
    with pytest.raises(ValueError):
        generate_apples(config)


def test_hard_world_keeps_positions_and_adds_grass():
    plain, hard = load_config(CONFIG), load_config(HARD_CONFIG)
    assert plain['trees'] == hard['trees']
    plain_apples, hard_apples = generate_apples(plain), generate_apples(hard)
    assert [(a.x, a.y) for a in plain_apples] == [(a.x, a.y) for a in hard_apples]
    assert {a.variant for a in hard_apples} > {'ripe'}
    assert any(a.hidden for a in hard_apples)
    assert hard_apples == generate_apples(hard)

    world = ET.fromstring(build_world_sdf(hard, hard_apples)).find('world')
    grass = [m for m in world.findall('model') if m.get('name').startswith('grass_')]
    assert len(grass) == len(hard['trees'])
    for model in grass:   # the robot must drive through the grass
        assert model.find('link').findall('visual') and not model.find('link').findall('collision')
    manifest = build_manifest(hard, hard_apples)
    assert {'variant', 'hidden'} <= set(manifest['apples'][0])


def test_grass_stays_clear_of_the_trunks():
    hard = load_config(HARD_CONFIG)
    for ti, blades in generate_grass(hard, generate_apples(hard)):
        tx, ty = hard['trees'][ti]
        assert all(math.hypot(b[0] - tx, b[1] - ty) >= hard['grass']['trunk_clearance']
                   for b in blades)


def test_plain_world_has_no_grass(config):
    assert generate_grass(config, generate_apples(config)) == []
    manifest = build_manifest(config, generate_apples(config))
    assert 'variant' not in manifest['apples'][0]


def _obstacle_config():
    return load_config(os.path.join(os.path.dirname(CONFIG), 'orchard_obstacles.yaml'))


def test_obstacle_world_keeps_positions_and_adds_static_boxes(config):
    hard = _obstacle_config()
    apples = generate_apples(hard)
    assert apples == generate_apples(config)
    models = ET.fromstring(build_world_sdf(hard, apples)).find('world').findall('model')
    obstacles = [m for m in models if m.get('name').startswith('obstacle_')]
    assert len(obstacles) == len(hard['obstacles'])
    assert all(m.find('static').text == 'true' for m in obstacles)


def test_obstacle_clearance_follows_the_yaw():
    log = {'position': [0.0, 0.0], 'size': [2.0, 0.2, 0.2], 'yaw': math.pi / 2}
    assert obstacle_clearance(log, (0.0, 0.9)) == 0.0
    assert obstacle_clearance(log, (0.9, 0.0)) == pytest.approx(0.8)


def test_obstacle_on_an_apple_raises(config):
    apples = generate_apples(config)
    bad = dict(config, obstacles=[{'position': [apples[0].x, apples[0].y], 'size': [0.4, 0.4, 0.4]}])
    with pytest.raises(ValueError):
        build_world_sdf(bad, apples)


def test_apples_only_collide_with_what_shares_their_mask(config):
    world = ET.fromstring(build_world_sdf(config))
    apple = next(m for m in world.find('world').findall('model') if m.get('name').startswith('apple_'))
    assert apple.find('.//collide_bitmask').text == '0x02'


def test_moved_orchard_moves_every_tree_by_at_least_one_metre(config):
    moved = load_config(os.path.join(os.path.dirname(CONFIG), 'orchard_moved.yaml'))
    assert len(moved['trees']) == len(config['trees'])
    assert all(math.dist(a, b) >= 1.0 for a in moved['trees'] for b in config['trees'])


def _real_config():
    return load_config(os.path.join(os.path.dirname(CONFIG), 'orchard_real.yaml'))


def test_real_world_keeps_positions_and_every_apple_is_different(config):
    real = _real_config()
    apples = generate_apples(real)
    assert [(a.x, a.y) for a in apples] == [(a.x, a.y) for a in generate_apples(config)]
    assert apples == generate_apples(real)
    assert len({a.shape for a in apples}) == len(apples) and len({a.shape.skin for a in apples}) > 2
    low, high = real['apples']['shape']['diameter']
    for shape in (a.shape for a in apples):
        assert low <= shape.diameter <= high and shape.height < shape.diameter
        assert 0.6 * 650 * shape.diameter**3 * math.pi / 6 < shape.mass < 0.30
    entry = build_manifest(real, apples)['apples'][0]
    assert {'variant', 'hidden', 'diameter', 'mass'} <= set(entry)


def test_red_orchard_is_the_real_one_without_half_green_apples():
    red, real = load_config(os.path.join(os.path.dirname(CONFIG), 'orchard_red.yaml')), _real_config()
    assert real['apples']['skins'].pop('blush') and red == real
    apples, others = generate_apples(red), generate_apples(_real_config())
    assert [(a.x, a.y, a.shape.spheres) for a in apples] == [(a.x, a.y, a.shape.spheres) for a in others]
    assert {a.shape.skin for a in apples} == {'red', 'striped', 'dark'}


def test_real_apple_rests_on_the_ground_in_any_position():
    shape = generate_apples(_real_config())[0].shape
    for rpy in ((0, 0, 0), (math.pi / 2, 0, 0), (0.3, 1.1, -2.0)):
        height = shape.rest_height(rpy)
        assert 0.48 * shape.height < height < 0.52 * shape.diameter
        lowest = (apple_mesh(shape)[0] @ rotation(rpy).T)[:, 2].min()
        assert -0.012 < lowest + height < 0.006      # the picture and the contact shape agree; the stalk (1 cm) may go into the ground


def test_real_world_files_and_rolling_resistance(tmp_path):
    real = _real_config()
    real['trees'] = real['trees'][:1]
    real['grass']['lawn']['density'] = 50
    apples = generate_apples(real)
    write_assets(real, apples, tmp_path)
    world = ET.fromstring(build_world_sdf(real, apples, tmp_path)).find('world')
    files = [e.text for e in world.iter() if (e.text or '').startswith('file://')]
    assert len(files) == 2 * len(apples) + 3 and all(os.path.isfile(f[7:]) for f in files)
    plugin = next(p for p in world.findall('plugin') if p.get('name') == 'applepic::RollingResistance')
    assert float(plugin.find('rolling').text) == real['apples']['rolling_resistance']['rolling']
    for model in world.findall('model'):
        if model.get('name').startswith('grass_'):
            assert not model.find('link').findall('collision')
        if model.get('name').startswith('apple_'):
            assert all(m.text == '0x02' for m in model.iter('collide_bitmask'))


def test_lawn_covers_the_ring_with_several_heights_and_not_the_trunk_foot():
    real = _real_config()
    (r0, r1), lawn = real['grass']['lawn']['ring'], real['grass']['lawn']
    for ti, blades in generate_lawn(real, generate_apples(real)):
        r = np.hypot(blades[:, 0] - real['trees'][ti][0], blades[:, 1] - real['trees'][ti][1])
        assert r.min() >= r0 and np.histogram(r, 4, (r0, r1))[0].min() > 1000
        assert (blades[:, 2] < lawn['height'][1]).mean() > 0.6 and (blades[:, 2] > lawn['tall'][0]).mean() > 0.2


def test_default_world_has_no_new_realism(config):
    sdf = build_world_sdf(config)
    assert 'RollingResistance' not in sdf and '<mesh>' not in sdf
