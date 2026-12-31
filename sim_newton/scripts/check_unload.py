#!/usr/bin/env python3
"""The arm empties full crates in the realistic world, where only friction holds an apple (night task T2, step 4). No ROS node, no GPU without --film.

Same twelve crates, same planner and same movements as scripts/check_unload.py, which does it in Gazebo with the apple attached to the
gripper. Here the motors are really soft (those of the training), so the arm bends by itself; the robot corrects what it expects for the
empty arm. `--error`, `--joints`: see there. The foam only holds the apples, the fingers go through it (D35).
`--orchard orchard_red.yaml`: the uneven apples of an orchard instead of perfect balls.
Writes OUT/crate_<n>.json. An apple that comes out is taken away: no pile.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import random
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton import ROOT  # noqa: E402
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'learning')]
from applepic_gazebo.apple_shape import draw_shape  # noqa: E402
from applepic_gazebo.orchard import Apple, load_config  # noqa: E402
from applepic_newton.physics import DAMPING, DRIVE_DAMPING, RATE, STIFFNESS, World  # noqa: E402
from applepic_newton.scene import Ground  # noqa: E402
from applepic_newton.urdf import expand, Robot  # noqa: E402
from check_unload import BLOCKED, CARRY, DOWN, FOLDED, FOR, FREE, Jam, MISSES, Motors, NO_WAY, PILES, Planner  # noqa: E402

BLOCK = 4                       # steps of physics between two orders: 120 Hz
LAG = (np.array(DRIVE_DAMPING) + DAMPING) / STIFFNESS      # s, how late each joint follows its target
SQUEEZE = 0.035                 # rad, how far beyond the apple the jaw is sent: 2.4 N m of the 2.94 of the servo
CLOSED = np.radians(12)         # jaw closed further than this: no apple of 6 cm in it
AGAIN = 0.03                    # m, around the place of a failed try: another apple is tried first
TRIM, TRIM_RATE = 0.06, 3.0     # rad, 1/s


class Slipped(Exception):
    """The apple left the gripper on the way."""


class Bench:
    def __init__(self, args, number, sizes, robot, config):
        rng = random.Random(number)
        if args.orchard:
            self.shapes = {n: draw_shape(rng, config['apples']) for n in sizes}
            sizes.update({n: s.diameter for n, s in self.shapes.items()})
        else:
            self.shapes = {n: replace(draw_shape(rng, config['apples']), diameter=d, height=d, mass=0.25 * (d / 0.09)**3, spheres=((0.0, 0.0, 0.0, d / 2),))
                           for n, d in sizes.items()}
        self.apples = [Apple(n, 0, -1.5, 0.15 * k, shape=s) for k, (n, s) in enumerate(self.shapes.items())]
        self.world = World(robot, config, self.apples, Ground(0, waves=()), (0.0, 0.0, 0.0), ((0.0, 0.0), (2.5, 2.5)), pad_friction=args.pad_friction)
        self.world.free_foam()
        self.expected, self.target, self.held, self.film = np.array(FOLDED), np.array(FOLDED), None, None
        self.lost_for, self.squeezing, self.trace, self.phase = 0.0, False, [], ''

    def local(self):
        poses = self.world.poses()
        base = np.linalg.inv(poses['base_footprint'])
        return {n: (base @ poses[n])[:3, 3] for n in self.shapes}

    def watch(self, contacts):
        """Remember how the apple sits in the gripper and what touches it, to explain a slip."""
        name = self.held or (self.trace[-1]['apple'] if self.trace else None)
        if name is None:
            return
        poses = self.world.poses()
        grip = np.linalg.inv(poses['gripper_link'])
        touch = {}
        for a, b, force, place in contacts:
            if name in (a, b):
                other = b if a == name else a
                touch.setdefault(other, []).append([round(force, 1), *(1000 * (grip @ [*place, 1])[:3]).round().astype(int).tolist()])
        self.trace.append({'t': round(self.world.time, 3), 'phase': self.phase, 'apple': name, 'jaw': round(float(np.degrees(self.world.joints()[5])), 1),
                           'lean': round(float(np.degrees(np.arccos(np.clip(poses['gripper_link'][2, 2], -1, 1))))),
                           'at': (1000 * (grip @ poses[name])[:3, 3]).round().astype(int).tolist(),
                           'place': (np.linalg.inv(poses['base_footprint']) @ poses[name])[:3, 3].round(3).tolist(), 'touch': touch})

    def advance(self):
        self.world.step(BLOCK)
        dt = BLOCK / RATE
        self.expected += (self.target - self.expected) * (1 - np.exp(-dt / LAG))
        contacts = self.world.contacts()
        self.held = self.world.held(contacts)
        self.lost_for = 0.0 if self.held else self.lost_for + dt
        if self.squeezing:
            self.watch(contacts)
        if self.film:
            self.film()
        return dt


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--crate', type=int, default=0)
    parser.add_argument('--error', type=float, default=0.01)
    parser.add_argument('--joints', type=float, default=0.01)
    parser.add_argument('--pad-friction', type=float, default=1.0)
    parser.add_argument('--squeeze', type=float, default=SQUEEZE, help='rad beyond the apple')
    parser.add_argument('--frozen-jaw', action='store_true', help='the jaw target does not follow an apple that moves between the fingers')
    parser.add_argument('--no-trim', action='store_true', help='the robot does not correct what its encoders show')
    parser.add_argument('--deep', type=float, nargs='+', default=(0.006, 0.012), help='m, how much lower than usual the fingers go around an apple')
    parser.add_argument('--orchard', help='apples of this config of applepic_gazebo (uneven shapes, any size), dropped in the crate, instead of perfect balls')
    parser.add_argument('--size-error', type=float, default=0.0, help='m, the robot takes each apple for larger or smaller by up to this')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--most', type=int, default=10, help='stop after this number of apples')
    parser.add_argument('--trace', action='store_true', help='how each apple sat in the gripper, step by step, in OUT/trace_<n>.jsonl')
    parser.add_argument('--look', type=Path, help='JSON {"poses": [...]}: only a picture of the full crate from the folded pose and from each of these (GPU)')
    parser.add_argument('--film', action='store_true', help='pictures in OUT/film, OUT/wrist and OUT/head (GPU)')
    parser.add_argument('--out', type=Path, default=ROOT / 'sim_newton/out/unload')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    planner = Planner()
    crates = json.loads((ROOT / 'learning/applepic_learning/crate_apples.json').read_text())
    crate = crates[3 * (args.crate % 4) if args.orchard else args.crate]        # dropped from the places of the crates of 9 cm apples: they never overlap
    sizes = {f'apple_{k}': a[3] for k, a in enumerate(crate)}
    config = load_config(str(ROOT / 'src/applepic_gazebo/config' / (args.orchard or 'orchard_real.yaml')))
    config['trees'] = []
    robot = Robot.read(expand(args.out / f'applepic_{args.crate}.urdf'))
    bench = Bench(args, args.crate, sizes, robot, config)
    world, rng = bench.world, np.random.default_rng([args.seed, args.crate])
    args.sag = None
    motors = Motors(planner.read('ready'), np.random.default_rng([args.seed, 1, args.crate]), args)
    last, trim = np.array(FOLDED), np.zeros(5)

    def send(q):
        """The robot corrects the bending of the empty arm, and slowly what its encoders still show; these are wrong by `bias`."""
        q = np.array(q, float)
        bench.target = q
        if not args.no_trim:            # the friction of the servos stops the arm up to 0.03 rad too early: fingers 7 mm too high
            trim[:] = np.clip(trim - TRIM_RATE * BLOCK / RATE * behind()[:5], -TRIM, TRIM)
        order = q + motors.bias
        order[:5] += motors.arm.gravity_torque(q) / motors.arm.stiffness[:5]
        if bench.squeezing and not args.frozen_jaw:       # constant torque, whatever the jaw meets
            order[5] = max(world.joints()[5] - args.squeeze, 0.0)
        order[:5] += trim
        world.move_arm(order)

    def behind():
        return world.joints() - motors.bias - bench.expected

    def rest(seconds):
        end = world.time + seconds
        while world.time < end:
            send(bench.target)
            bench.advance()

    def go(q, speed, watch=True, holding=False):
        nonlocal last
        a, b, start = last, np.array(q, float), world.time
        seconds, blocked = max(0.15, 1.5 * np.abs(b - a).max() / speed), 0.0
        while (s := (world.time - start) / seconds) < 1:
            send(a + (3 * s**2 - 2 * s**3) * (b - a))
            dt = bench.advance()
            blocked = blocked + dt if np.abs(behind()[:5]).max() > BLOCKED else 0.0
            if watch and blocked > FOR:
                last = world.joints() - motors.bias
                raise Jam
            if holding and bench.lost_for > 0.2:
                last = bench.target.copy()
                raise Slipped
        send(b)
        last = b

    def outside(inside):
        places = bench.local()
        return [n for n in inside if places[n][2] < 0.13 and places[n][0] > 0.18]

    def take(plan, inside):
        nonlocal last
        passed, wide = [], plan['down'][5]
        lifting = False
        try:
            for q in plan['go'][1:]:
                go(q, FREE)
                passed.append(q)
            go(plan['down'], DOWN)
            rest(0.4)
            jaw = np.array(plan['down'])
            while bench.held is None and jaw[5] > 0.05:
                jaw[5] -= 0.01
                send(jaw)
                bench.advance()
            jaw[5] = (world.joints() - motors.bias)[5] - args.squeeze
            bench.squeezing, bench.trace, bench.phase, end = True, [], 'squeeze', world.time + 0.6
            while world.time < end:
                send(jaw)
                bench.advance()
            last = jaw
            if bench.held is None:
                if world.joints()[5] < CLOSED:
                    raise LookupError
                bench.lost_for = -0.5           # something keeps the jaw open, maybe an apple pressed against a board: the way up will tell
            lifting = True
            if bench.held:
                grip = world.poses()
                grip = (np.linalg.inv(grip['gripper_link']) @ grip[bench.held])[:3, 3]
                detail.append(f'jaw {np.degrees(world.joints()[5]):.0f} deg, apple at {np.round(1000 * grip).astype(int).tolist()} mm in the gripper')
            for k, q in enumerate([plan['up'], *plan['carry'][1:]]):
                bench.phase = 'carry' if k else 'up'
                go([*q[:5], jaw[5]], CARRY, holding=True)
                passed.append([*q[:5], wide])
            rest(0.4)
            bench.squeezing = False
            go([*plan['carry'][-1][:5], plan['home'][0][5]], 3.0)
            rest(0.5)
            gone = outside(inside)
            for q in plan['home'][1:]:
                go(q, FREE)
            return ('out' if gone else 'dropped'), gone
        except (Jam, LookupError, Slipped) as problem:
            what = {Jam: 'jammed', LookupError: 'missed', Slipped: 'slipped'}[type(problem)]
            detail.append(f'{"holding" if bench.held else "empty"}, {len(passed)} poses done, joints off by {np.round(behind(), 2).tolist()}')
            if what == 'jammed' and bench.held and lifting:
                for q in [*passed[len(plan['go']):][::-1], plan['up']]:
                    go([*q[:5], last[5]], CARRY, watch=False)
            bench.squeezing = False
            go([*last[:5], wide], 3.0, watch=False)
            rest(0.3)
            if what == 'missed':
                go(plan['down'], FREE, watch=False)
            for q in passed[::-1]:
                go(q, CARRY, watch=False)
            go(FOLDED, FREE, watch=False)
            return what, outside(inside)

    send(FOLDED)
    rest(1.0)
    base = world.poses()['base_footprint']
    for (name, _), (x, y, z, _) in zip(sizes.items(), crate):
        turn = Rotation.from_euler('xyz', bench.shapes[name].rpy).as_quat() if args.orchard else (0.0, 0.0, 0.0, 1.0)
        world.place(name, (base @ [x, y, z + 0.001, 1.0])[:3], turn)
    rest(3.0 if args.orchard else 1.0)
    supposed = {n: d + args.size_error * rng.uniform(-1, 1) if args.size_error else d for n, d in sizes.items()}
    if args.film or args.look:
        start_film(args, bench, robot, config)
    if args.look:
        for q in json.loads(args.look.read_text())['poses']:
            go(q, FREE)
            rest(0.5)
            go(FOLDED, FREE)
        planner.process.stdin.close()
        return
    begin, start_pose = world.time, world.poses()['base_footprint'][:2, 3].copy()
    out, fallen, log, wrong, tight, detail, failed = [], [], [], 0, 0, [], []

    def park(name):
        world.place(name, (-1.5, 0.15 * int(name.split('_')[1]), sizes[name] / 2 + 0.002))
    while len(out) < args.most:
        places = bench.local()
        for n in sizes:
            p = places[n]
            if n not in out and n not in fallen and (p[2] < 0.15 or p[2] < 0.33 and not (-0.25 < p[0] < 0.16 and abs(p[1]) < 0.26)):
                fallen.append(n)
                print(f'  {n} fallen at {np.round(p, 2).tolist()}', flush=True)
                park(n)
        inside = {n: places[n] for n in sizes if n not in out and n not in fallen}
        if not inside or wrong >= MISSES or tight >= NO_WAY:
            break
        believed = []
        for n, p in inside.items():
            aside = rng.normal(size=3)
            believed.append([*(p + args.error * aside / np.linalg.norm(aside)).tolist(), supposed[n]])
        skip = [k for k, b in enumerate(believed) if any(np.linalg.norm(np.subtract(b[:3], f)) < AGAIN for f in failed)]
        for deep, skipped in ((args.deep, skip), ((0.0, 0.004), skip), (args.deep, []), ((0.0, 0.004), []))[:4 if skip else 2]:          # deep between the fingers if the floor allows it: nearer the tips, a big apple is squeezed out
            plan = planner.ask(apples=believed, start=last.tolist(), folded=FOLDED, to=PILES, deep=deep, skip=skipped, seed=int(rng.integers(1 << 30)))
            if plan:
                break
        if plan is None:
            tight += 1
            log.append(['no way in', None, len(inside), [[*np.round(p, 3).tolist(), sizes[n]] for n, p in inside.items()] if len(inside) < 4 else None])
            print(f'  {len(inside)} left: no way in', flush=True)
            continue
        tight, start, bench.trace = 0, world.time, []
        detail.clear()
        what, gone = take(plan, inside)
        log.append([what, round(1000 * plan['room'], 1), len(inside), round(world.time - start, 1), round(sizes[list(inside)[plan['index']]], 3), *detail])
        print(f'  {len(inside)} left: {what}, {log[-1][3]} s {detail}', flush=True)
        if args.trace:
            with open(args.out / f'trace_{args.crate}.jsonl', 'a') as f:
                f.write(json.dumps({'what': what, 'size': log[-1][4], 'trace': bench.trace}) + '\n')
        # An apple let go outside on purpose is out; one that left the gripper earlier has fallen
        wrong = 0 if what == 'out' else wrong + 1
        failed = [] if what == 'out' else [*failed, believed[plan['index']][:3]]
        for n in gone if what == 'out' else ():
            out.append(n)
            park(n)
    r = {'crate': args.crate, 'apples': len(sizes), 'out': len(out), 'fallen': len(fallen), 'left': len(sizes) - len(out) - len(fallen),
         **{k: sum(e[0] == k for e in log) for k in ('missed', 'slipped', 'jammed', 'dropped', 'no way in')}, 'seconds': round(world.time - begin, 1),
         'robot_moved_mm': round(1000 * float(np.linalg.norm(world.poses()['base_footprint'][:2, 3] - start_pose)), 1),
         'options': {k: v for k, v in vars(args).items() if k != 'out'}, 'log': log}
    (args.out / f'crate_{args.crate}.json').write_text(json.dumps(r, indent=1))
    print({k: v for k, v in r.items() if k not in ('log', 'options')}, flush=True)
    planner.process.stdin.close()


def start_film(args, bench, robot, config):
    """Pictures of a camera beside the crate and of both cameras of the robot, 15 per second."""
    import cv2

    from applepic_newton.orchard import look_at, robot_cameras
    from applepic_newton.ovrtx_camera import Images, MODES
    from applepic_newton.scene import apple_parts, far_part, grass_part, ground_part, robot_parts, soil_material
    from applepic_newton.usd import write_scene
    ground, field = bench.world.ground, ((0.0, 0.0), (2.5, 2.5))
    views = robot_cameras(robot)
    views['film'] = dict(body='', offset=look_at((0.95, 0.80, 0.95), (0.13, -0.03, 0.17)), width=960, height=540, hfov=0.9, near=0.05)
    parts = [ground_part(ground, *field, soil_material()), far_part(*field, args.out), grass_part(ground, (0.3, 0.0), 1.0, config, [], args.out, hole=0.0),
             *apple_parts(config, [replace(a, shape=replace(a.shape, spheres=a.shape.spheres * 6)) for a in bench.apples], args.out), *robot_parts(robot)]
    usd = args.out / 'scene.usdc'
    usd.unlink(missing_ok=True)
    write_scene(usd, parts, views, MODES['pathtracing'], sky=3000.0)
    images = Images(usd, sorted(({p.body for p in parts} | {v['body'] for v in views.values()}) - {''}), log=str(args.out / 'ovrtx.log'))
    for name in views:
        (args.out / name).mkdir(exist_ok=True)
    images.place(bench.world.poses())
    for _ in range(30):
        images.render(list(views), 1 / 30)
    count = 0

    def shoot():
        nonlocal count
        count += 1
        if count % 8 == 0:
            images.place(bench.world.poses())
            for name, shot in images.render(list(views), 8 * BLOCK / RATE).items():
                cv2.imwrite(str(args.out / name / f'{count // 8:06d}.jpg'), shot[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
    bench.film = shoot


if __name__ == '__main__':
    main()
