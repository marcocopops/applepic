#!/usr/bin/env python3
"""Rolling resistance of the apples in Gazebo, compared to the computed one (~20 s, no GPU).

An apple pushed at 0.5 m/s must stop; on a slope it must stay, or roll as fast as computed. Balls first, for which the computation is
exact, then apples of orchard_real.yaml. Run it with ROS and the workspace sourced. Usage: scripts/check_rolling.py [--output f.json]
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import multiprocessing
import os
import random
import sys
import tempfile

from applepic_gazebo.apple_shape import draw_shape
from applepic_gazebo.orchard import _apple, Apple, build_world_sdf, load_config, write_assets
from ament_index_python.packages import get_package_prefix

SPEED, G, SECONDS = 0.5, 9.8, 6.0


def simulate(config, apples, folder, slope_deg=0.0, speed=0.0):
    """{name: (metres rolled along x, last speed)}. The slope goes down towards +x: gravity is tilted, not the ground."""
    from gz.math7 import Vector3d
    from gz.sim8 import Link, Model, TestFixture, World, world_entity
    a = math.radians(slope_deg)
    write_assets(config, apples, folder)
    sdf = build_world_sdf({**config, 'trees': []}, apples, folder)
    sdf = sdf.replace('<physics name="1ms"', f'<gravity>{G * math.sin(a):.6f} 0 {-G * math.cos(a):.6f}</gravity>\n    <physics name="1ms"')
    sdf = '\n'.join(line for line in sdf.split('\n') if 'sensors-system' not in line and 'ogre2' not in line)
    sdf = sdf.replace('</plugin>\n    <plugin filename="gz-sim-imu', '<plugin filename="gz-sim-imu')
    sdf = sdf.replace('<real_time_factor>1.0', '<real_time_factor>0')         # as fast as it can
    path = os.path.join(folder, 'world.sdf')
    with open(path, 'w') as f:
        f.write(sdf)
    fixture, links, start, end = TestFixture(path), {}, {}, {}
    settle, push = (500, 10) if speed else (1, 0)      # steps of 1 ms; on a slope the clock starts at once

    def before(info, ecm):
        if not links:
            world = World(world_entity(ecm))
            for apple in apples:
                links[apple.name] = Link(Model(world.model_by_name(ecm, apple.name)).link_by_name(ecm, 'link'))
                links[apple.name].enable_velocity_checks(ecm, True)
        if info.iterations == settle:
            for apple in apples:
                start[apple.name] = links[apple.name].world_pose(ecm).pos().x()
        if speed and settle <= info.iterations < settle + push:      # a push that starts it rolling without sliding
            for apple in apples:
                mass = links[apple.name].world_inertial(ecm).mass_matrix()
                height, inertia = links[apple.name].world_pose(ecm).pos().z(), mass.principal_moments().x()
                links[apple.name].add_world_wrench(ecm, Vector3d(mass.mass() * speed / (0.001 * push), 0, 0),
                                                   Vector3d(0, inertia * speed / height / (0.001 * push), 0))

    def after(info, ecm):
        for name, link in links.items():
            if name in start:
                end[name] = (link.world_pose(ecm).pos().x() - start[name], link.world_linear_velocity(ecm).x())

    fixture.on_pre_update(before)
    fixture.on_post_update(after)
    fixture.finalize()
    fixture.server().run(True, settle + int(1000 * SECONDS), False)
    return end


def ball(config, diameter, coefficient, slope, speed):
    """One ball: a computed distance and the measured one."""
    config = {**config, 'apples': {'radius': diameter / 2, 'mass': 0.25 * (diameter / 0.09)**3,
                                   'rolling_resistance': {'rolling': coefficient, 'torsional': 0.003} if coefficient else None}}
    with tempfile.TemporaryDirectory() as folder:
        moved, last = simulate(config, [Apple('apple_0', 0, 0.0, 0.0)], folder, slope, speed)['apple_0']
    a = math.radians(slope)
    pull, hold = G * math.sin(a) / 1.4, coefficient * G * math.cos(a) / (1.4 * diameter / 2)   # solid ball: 7/5
    if speed:
        expected = speed**2 / (2 * hold) if hold else speed * SECONDS
    else:
        expected = max(0.0, pull - hold) * SECONDS**2 / 2
    return {'diameter_cm': 100 * diameter, 'expected_m': round(expected, 3), 'measured_m': round(moved, 3),
            'last_speed_mps': round(last, 4), 'ok': abs(moved - expected) < max(0.01, 0.05 * expected)}


def many(config, slope, speed, count=20):
    """Apples of the config, side by side."""
    rng = random.Random(1)
    apples = [Apple(f'apple_{k}', 0, 0.0, 0.3 * k, shape=draw_shape(rng, config['apples'])) for k in range(count)]
    with tempfile.TemporaryDirectory() as folder:
        end = simulate(config, apples, folder, slope, speed)
    moved = sorted(m for m, _ in end.values())
    return {'count': count, 'median_m': round(moved[count // 2], 3), 'min_m': round(moved[0], 3), 'max_m': round(moved[-1], 3),
            'still_moving': sum(abs(v) > 0.005 for _, v in end.values())}


def own_partition():
    os.environ['GZ_PARTITION'] = f'rolling_{os.getpid()}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='src/applepic_gazebo/config/orchard_real.yaml')
    parser.add_argument('--output', default='artifacts/rolling.json')
    args = parser.parse_args()
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.path.join(get_package_prefix('applepic_gz_plugins'), 'lib', 'applepic_gz_plugins')
    config = load_config(args.config)
    rolling = config['apples']['rolling_resistance']['rolling']
    cases = {'pushed, no resistance': (0.0, 0.0, SPEED), 'pushed': (rolling, 0.0, SPEED), 'at rest on 5 deg': (rolling, 5.0, 0.0),
             'at rest on 8 deg': (rolling, 8.0, 0.0), 'at rest on 5 deg, resistance of 2 mm': (0.002, 5.0, 0.0)}
    result = {'rolling_resistance_m': rolling}
    with ProcessPoolExecutor(6, initializer=own_partition, max_tasks_per_child=1, mp_context=multiprocessing.get_context('spawn')) as pool:
        jobs = {name: [pool.submit(ball, config, d, *case) for d in (0.06, 0.075, 0.09)] for name, case in cases.items()}
        apples = {'apples pushed': pool.submit(many, config, 0.0, SPEED), 'apples at rest on 5 deg': pool.submit(many, config, 5.0, 0.0)}
        for name, job in jobs.items():
            result[name] = [j.result() for j in job]
            print(name, *map(json.dumps, result[name]), sep='\n  ')
        for name, job in apples.items():
            result[name] = job.result()
            print(name, json.dumps(result[name]))
    ok = all(r['ok'] for name in cases for r in result[name]) and result['apples pushed']['still_moving'] == 0
    print('PASS' if ok else 'FAIL')
    os.makedirs(os.path.dirname(args.output) or '.', exist_ok=True)
    with open(args.output, 'w') as f:
        json.dump({**result, 'passed': ok}, f, indent=2)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
