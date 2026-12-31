#!/usr/bin/env python3
"""The arm empties full crates in Gazebo, knowing them only with errors. Run by scripts/check_unload.sh, next to a simulation.

Crates: the twelve of learning/applepic_learning/crate_apples.json (10 apples each: 9 cm, 6 cm, mixed). At every look the planner
(learning/scripts/unload_arm.py) gets each apple `--error` metres away from its true place, in a random direction. `--joints`: each
joint stands that far [rad] from what its encoder says, for a whole crate. `--sag`: motors as soft as those of the training, so that the weight of the
arm and of the apple bends it; `model` = the robot corrects what it expects for the empty arm, `none` = it corrects nothing.
A missed apple is looked at again. The apple is let go on a pile outside, then taken away. It is held by the attachment of `apple_holder`.
Writes OUT/unload.json. PASS: 95 % of the apples out, none fallen elsewhere.
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(ROOT, 'learning'))
FOLDED = [-1.7959, -1.2933, -1.2654, -1.1502, 0.0942, 0.0]
JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
PILES = [[0.32, -0.17, 0.10], [0.36, -0.10, 0.10], [0.39, 0.0, 0.10], [0.40, 0.08, 0.10]]      # further left, the gripper would turn over on the way
FREE, CARRY, DOWN = 1.6, 0.8, 0.5         # rad/s, fastest joint
MISSES = 8                                # failed tries in a row before a crate is given up
NO_WAY = 6                                # looks in a row without any grasp before it is given up
BLOCKED, FOR = 0.15, 0.2                  # rad, s: a joint this far from its target for this long is blocked


class Planner:
    def __init__(self):
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        env |= {'CUDA_VISIBLE_DEVICES': '', 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1'}
        self.process = subprocess.Popen(['.venv/bin/python', 'scripts/unload_arm.py'], cwd=os.path.join(ROOT, 'learning'), env=env,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def read(self, key):
        for line in self.process.stdout:
            if line.startswith('{') and key in (reply := json.loads(line)):
                return reply[key]
        sys.exit('FAIL: the planner stopped (learning/scripts/unload_arm.py)')

    def ask(self, **request):
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        return self.read('answer')


class Jam(Exception):
    """The arm is blocked: the encoders say so."""


class Motors:
    """What the joints really do when the robot asks for `q`."""

    def __init__(self, numbers, rng, args):
        from applepic_learning import so101
        zero = np.zeros(6)
        numbers = {k: np.array(v) for k, v in numbers.items()}
        self.arm = so101.Arm(lower=zero, upper=zero, effort_limit=zero, **numbers)
        self.rng, self.args = rng, args
        self.new_crate()

    def new_crate(self):
        self.bias = np.append(self.args.joints * self.rng.choice([-1, 1], 5), 0)
        self.soft = np.exp(self.rng.uniform(np.log(1 / 1.15), np.log(1 / 0.85), 5))

    def real(self, q, load):
        """`load`: kg in the gripper."""
        q = np.asarray(q, float)
        moved = q + self.bias
        if self.args.sag:
            arm = self.arm
            down = arm.gravity_torque(q, load, (0.03, 0, -0.10)) / arm.stiffness[:5] * self.soft
            if self.args.sag == 'model':
                down = down - arm.gravity_torque(q) / arm.stiffness[:5]
            moved[:5] -= down
        return moved


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', default='artifacts/unload')
    parser.add_argument('--crates', default='0', help='numbers of the crates, 0 to 11, separated by commas')
    parser.add_argument('--error', type=float, default=0.0)
    parser.add_argument('--joints', type=float, default=0.0)
    parser.add_argument('--sag', choices=('model', 'none'))
    parser.add_argument('--trace', action='store_true', help='print every apple after every movement')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()

    from applepic_gazebo.orchard import _apple, Apple, load_config
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.transport13 import Node as GzNode
    import rclpy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64MultiArray

    planner = Planner()
    rclpy.init()
    node = rclpy.create_node('check_unload')
    joints, held, holder, clock, poses = {}, [False], [], [0.0], {}

    def on_joints(msg):
        clock[0] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        joints.update(zip(msg.name, msg.position))

    def on_hold(msg):
        held[0] = msg.data
        holder[:] = [1]
    node.create_subscription(JointState, '/joint_states', on_joints, 1)
    node.create_subscription(Bool, '/gripper/holding', on_hold, 1)
    commands = node.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)
    gz = GzNode()
    gz.subscribe(Pose_V, '/world/orchard/pose/info', lambda msg: poses.update(
        {p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose if p.name.startswith('apple_') or p.name == 'applepic'}))

    def wait(condition, seconds, what):
        end = time.monotonic() + seconds
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.005)
            if time.monotonic() > end:
                sys.exit(f'FAIL: {what}')

    def rest(seconds):
        start = clock[0]
        wait(lambda: clock[0] >= start + seconds, 40, 'the clock stopped')

    def pause(stop):
        gz.request('/world/orchard/control', WorldControl(pause=stop), WorldControl, Boolean, 2000)

    motors = Motors(planner.read('ready'), np.random.default_rng([args.seed, 1]), args)
    load = [0.0]
    last = [np.array(FOLDED), np.array(FOLDED)]        # end of the last movement, last target sent

    def send(q):
        last[1] = np.array(q, float)
        commands.publish(Float64MultiArray(data=motors.real(q, load[0]).tolist()))

    def behind():
        """How far each joint is from its target, as the encoders tell."""
        return np.array([joints[n] for n in JOINTS]) - motors.real(last[1], load[0])

    def go(q, speed, watch=True):
        """Straight joint line, slow at both ends. Raises Jam when a joint of the arm is blocked."""
        a, b, start = last[0], np.array(q, float), clock[0]
        free = start
        seconds = max(0.15, 1.5 * np.abs(b - a).max() / speed)
        while (s := (clock[0] - start) / seconds) < 1:
            send(a + (3 * s**2 - 2 * s**3) * (b - a))
            rclpy.spin_once(node, timeout_sec=0.005)
            if np.abs(behind()[:5]).max() < BLOCKED:
                free = clock[0]
            elif watch and clock[0] > free + FOR:
                last[0] = last[1] + behind()
                raise Jam
        send(b)
        last[0] = b
        if args.trace:
            print('   ', round(clock[0], 2), 'held' if held[0] else '', 'joints off by', np.round([b[j] - joints[n] for j, n in enumerate(JOINTS)], 2).tolist(),
                  {n: np.round(local(n), 2).tolist() for n in poses if n != 'applepic' and poses[n][0] > -1}, flush=True)

    config = load_config(os.path.join(ROOT, 'src/applepic_gazebo/config/orchard.yaml'))['apples']
    with open(os.path.join(ROOT, 'learning/applepic_learning/crate_apples.json')) as f:
        crates = json.load(f)
    wait(lambda: 'applepic' in poses and set(JOINTS) <= set(joints) and holder and commands.get_subscription_count(), 60, 'no simulation')
    rest(1.0)
    robot = poses['applepic']
    parked, results, lost = 0, [], []

    def local(name):
        """The robot stands still at the origin, unless the arm pushed it."""
        return [a - b for a, b in zip(poses[name], poses['applepic'])]

    def park(name):
        nonlocal parked
        request = Pose(name=name)
        request.position.x, request.position.y, request.position.z = -3.0 - 0.2 * (parked // 20), -2.0 + 0.2 * (parked % 20), 0.05
        parked += 1
        gz.request('/world/orchard/set_pose', request, Pose, Boolean, 2000)

    def take(plan, sizes, inside):
        """One pick and place: what happened, and the apple that came out."""
        passed = []                          # poses gone through, to come back the same way
        wide = plan['down'][5]
        try:
            for q in plan['go'][1:]:
                go(q, FREE)
                passed.append(q)
            go(plan['down'], DOWN)
            rest(0.15)
            jaw = np.array(plan['down'])
            while not held[0] and jaw[5] > 0.05:
                jaw[5] -= 0.02
                send(jaw)
                rest(0.016)
            jaw[5] -= 0.15
            send(jaw)
            rest(0.2)
            last[0] = jaw
            if not held[0]:
                raise LookupError
            name = min(inside, key=lambda n: np.linalg.norm(np.subtract(local(n), inside[plan['name']])))
            load[0] = 0.25 * (sizes[name] / 0.09)**3
            for q in [plan['up'], *plan['carry'][1:]]:
                go([*q[:5], jaw[5]], CARRY)
                passed.append([*q[:5], wide])
            kept = held[0]
            rest(0.1)
            go([*plan['carry'][-1][:5], plan['home'][0][5]], 3.0)
            load[0] = 0.0
            rest(0.3)
            outside = [n for n in inside if local(n)[2] < 0.13 and local(n)[0] > 0.18]
            for q in plan['home'][1:]:
                go(q, FREE)
            return ('out' if kept and outside else 'dropped'), outside[0] if kept and outside else None
        except (Jam, LookupError) as problem:
            what = 'jammed' if isinstance(problem, Jam) else 'missed'
            if what == 'jammed':
                lost.append(f'{"holding" if held[0] else "empty"}, {len(passed)} poses done, joints off by {np.round(behind(), 2).tolist()}')
                if held[0] and len(passed) > len(plan['go']) - 1:           # on its way out: back over the crate first, or the apple falls outside
                    for q in [*passed[len(plan['go']):][::-1], plan['up']]:
                        go([*q[:5], jaw[5]], CARRY, watch=False)
            load[0] = 0.0
            go([*last[0][:5], wide], 3.0, watch=False)          # open, wait for the apple to roll away, go back up the same way
            rest(0.3)
            if what == 'missed':
                go(plan['down'], FREE, watch=False)
            for q in passed[::-1]:
                go(q, CARRY, watch=False)
            go(FOLDED, FREE, watch=False)
            return what, None

    for number in map(int, args.crates.split(',')):
        rng = np.random.default_rng([args.seed, number])
        motors.new_crate()
        go(FOLDED, FREE)
        sizes, wrong, out, fallen, log, tight = {}, 0, [], [], [], 0
        for k, (x, y, z, d) in enumerate(crates[number]):
            name = f'apple_{number}_{k}'
            sizes[name] = d
            sdf = _apple(Apple(name, 0, robot[0] + x, robot[1] + y), {**config, 'radius': d / 2, 'mass': 0.25 * (d / 0.09)**3})
            low = f'{d / 2} 0 0 0</pose>'
            assert low in sdf
            sdf = sdf.replace(low, f'{z + robot[2] + 0.001} 0 0 0</pose>', 1)
            sdf = sdf.replace('<collide_bitmask>0x02<', '<collide_bitmask>0x06<')     # 0x02: the foam, 0x04: the fingers
            gz.request('/world/orchard/create', EntityFactory(sdf=f'<sdf version="1.9">{sdf}</sdf>'), EntityFactory, Boolean, 2000)
        wait(lambda: set(sizes) <= set(poses), 20, 'apples not spawned')
        rest(1.0)
        begin, planning = clock[0], 0.0
        while True:
            for n in sizes:                   # out of the crate without being asked: on the ground, or on a part of the robot
                p = local(n)
                if n not in out and n not in fallen and (p[2] < 0.15 or p[2] < 0.33 and not (-0.25 < p[0] < 0.16 and abs(p[1]) < 0.26)):
                    fallen.append(n)
                    park(n)
                    rest(0.1)
            inside = {n: local(n) for n in sizes if n not in out and n not in fallen}
            if not inside or wrong >= MISSES or tight >= NO_WAY:
                break
            believed = []
            for n, p in inside.items():
                aside = rng.normal(size=3)
                believed.append([*(np.array(p) + args.error * aside / np.linalg.norm(aside)).tolist(), sizes[n]])
            pause(True)
            started = time.monotonic()
            plan = planner.ask(apples=believed, start=last[0].tolist(), folded=FOLDED, to=PILES, seed=int(rng.integers(1 << 30)))
            moving = time.monotonic()
            planning += moving - started
            pause(False)
            if plan is None:
                tight += 1
                log.append(['no way in', None, len(inside)])
                print(f'  {len(inside)} left: no way in', flush=True)
                continue
            tight = 0
            plan['name'] = list(inside)[plan['index']]
            start = clock[0]
            lost.clear()
            what, name = take(plan, sizes, inside)
            log.append([what, round(1000 * plan['room'], 1), len(inside), round(clock[0] - start, 1)])
            print(f'  {len(inside)} left: {what}, {log[-1][1]} mm of room, {log[-1][3]} s simulated{" (" + lost[0] + ")" if lost else ""}; wall clock: planned in {moving - started:.1f} s, '
                  f'moved in {time.monotonic() - moving:.1f} s', flush=True)
            if name:
                out.append(name)
                wrong = 0
                park(name)
            else:
                wrong += 1
        tries = [e for e in log if e[0] != 'no way in']
        results.append({'crate': number, 'apples': len(sizes), 'out': len(out), 'fallen': len(fallen), 'left': len(sizes) - len(out) - len(fallen),
                        'missed': sum(e[0] == 'missed' for e in log), 'jammed': sum(e[0] == 'jammed' for e in log), 'dropped': sum(e[0] == 'dropped' for e in log),
                        'seconds': round(clock[0] - begin, 1), 'planning': round(planning, 1), 'log': log,
                        'robot_moved_mm': round(1000 * float(np.hypot(poses['applepic'][0] - robot[0], poses['applepic'][1] - robot[1])), 1)})
        r = results[-1]
        print(f'crate {number}: {r["out"]}/10 out, {r["fallen"]} fallen elsewhere, {r["left"]} left, {r["missed"]} missed, {r["dropped"]} dropped, {r["jammed"]} jams, '
              f'{len(tries)} tries, {r["seconds"]:.0f} s simulated, {r["planning"]:.0f} s of planning', flush=True)
        for n in inside if wrong >= MISSES or tight >= NO_WAY else ():
            park(n)
        with open(os.path.join(args.output, 'unload.json'), 'w') as f:
            json.dump({'options': {k: v for k, v in vars(args).items() if k != 'output'}, 'crates': results}, f, indent=1)
    planner.process.stdin.close()
    total, taken = sum(r['apples'] for r in results), sum(r['out'] for r in results)
    fallen = sum(r['fallen'] for r in results)
    passed = taken >= 0.95 * total and fallen == 0
    print(f'{"PASS" if passed else "FAIL"}: {taken}/{total} apples out, {fallen} fallen elsewhere')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
