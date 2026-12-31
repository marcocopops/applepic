#!/usr/bin/env python3
"""Full crates emptied at the depot in the realistic world, one trip after the other: the robot arrives, the arm empties the crate with its own eyes
(/unload), the apples lie on the ground in rows, the robot leaves in reverse (step 3 of FULL_MISSION.md, D49).

  scripts/check_depot.py [--trips 3 --seed 0 --joints 0.01 --film]        # ROS and the workspace sourced; GPU

The robot knows its place by the simulated RTK GPS, its crate by the wrist camera, and that ten apples are in it. The truth fills the crate between two trips and judges at the end.
PASS: 28 apples of 30 (the same share for fewer) on the marked area, none ever under a wheel. Writes result.json, the pictures of the robot (OUT/robot) and of the film camera.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

from geometry_msgs.msg import Point, TransformStamped, Twist
from rclpy.action import ActionClient

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from check_newton import Check, flat  # noqa: E402

WHEEL, SIDE = 0.125, (0.255, 0.305)        # m: radius of the wheels, |y| of their sides in the robot frame
AREA = (0.75, 0.45)


def matrix(t):
    from applepic_skills.kinematics import quat_matrix
    out = np.eye(4)
    out[:3, :3] = quat_matrix((t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
    out[:3, 3] = t.translation.x, t.translation.y, t.translation.z
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trips', type=int, default=3)
    parser.add_argument('--apples', type=int, default=10, help='in the crate at each trip')
    parser.add_argument('--first', type=int, default=0, help='number of the first crate, 0 to 3')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--joints', type=float, default=0.01, help='rad, each joint stands that far from what its encoder says')
    parser.add_argument('--config', default=str(ROOT / 'src/applepic_gazebo/config/orchard_red.yaml'))
    parser.add_argument('--localization', choices=('truth', 'gps'), default='gps')
    parser.add_argument('--rtf', type=float, default=1.0)
    parser.add_argument('--film', action='store_true', help='pictures of a camera beside the depot in OUT/film')
    parser.add_argument('--view', default='-1.35 -1.45 1.15  0.05 0.0 0.08  0.85', help='of the film camera')
    parser.add_argument('--drive-only', action='store_true', help='the arm does nothing and every place is said to be filled: how well the robot stops, no GPU, ~1 min')
    parser.add_argument('--limit', type=float, default=900.0, help='simulated s per trip')
    parser.add_argument('--output', default=str(ROOT / 'artifacts/depot'))
    args = parser.parse_args()
    from applepic_interfaces.action import Unload
    from applepic_mission.depot import Carpet, DepotRun
    import yaml
    out = Path(args.output).resolve()
    (out / 'robot').mkdir(parents=True, exist_ok=True)
    for old in (*(out / 'robot').glob('*'), *(p for d in ('film', 'film_head', 'film_wrist') for p in (out / d).glob('*.jpg'))):
        old.unlink()
    count = args.trips * args.apples
    check = Check(args, ['x:=1.9', 'y:=0.25', f'yaw:={math.pi - 0.3}', f'localization:={args.localization}', 'gps_bias:=0.0', 'gps_noise:=0.02', f'unload:={str(not args.drive_only).lower()}', f'unload_record:={out}/robot'],
                  f'--bench {count} --depot --seed {args.seed} --joint-error {args.joints}' + (f' --view {args.view}' if args.film else '') + (' --no-images' if args.drive_only else ''))
    drive = check.node.create_publisher(Twist, '/cmd_vel', 10)
    place = check.node.create_publisher(TransformStamped, '/world/place', 100)
    client = ActionClient(check.node, Unload, 'unload')
    crates = json.loads((ROOT / 'learning/applepic_learning/crate_apples.json').read_text())
    carpet, trips, nearest, at_rest, run_over, touched, stops = Carpet(), [], [9.0], {}, [], [], []

    def local(name):
        return (np.linalg.inv(matrix(check.truth['base_footprint'])) @ matrix(check.truth[name]))[:3, 3]

    def fill(names, crate):
        base = matrix(check.truth['base_footprint'])
        for name, (x, y, z, _) in zip(names, crate):
            msg = TransformStamped(child_frame_id=name)
            t = msg.transform.translation
            t.x, t.y, t.z = (base @ [x, y, z + 0.002, 1.0])[:3].tolist()
            msg.transform.rotation = check.truth[name].rotation          # at rest since the start
            place.publish(msg)

    def watch(names):
        """Distance from the wheels to the apples on the ground, in truth."""
        for name in names:
            x, y, z = local(name)
            if z < 0.12:
                # The wheel is round: an apple in front of it is under the curve of the tread
                above, aside = math.hypot(x, z - WHEEL) - WHEEL, max(0.0, SIDE[0] - abs(y), abs(y) - SIDE[1])
                gap = math.hypot(max(0.0, above), aside) - sizes[name] / 2
                nearest[0] = min(nearest[0], gap)
                if gap < 0 and name not in touched:
                    touched.append(name)
                if abs(x) < 0.06 and aside < 0.02 and name not in run_over:
                    run_over.append(name)
    try:
        check.wait(lambda: check.truth and '/localization/odom' in check.last and '/joint_states' in check.last and (args.drive_only or client.server_is_ready()), 90, 'world or /unload not ready')
        check.sleep(2.0)
        sizes = {a['name']: a['diameter'] for a in yaml.safe_load((check.out / 'apples.yaml').read_text())['apples']}
        manifest = list(sizes)
        for trip in range(args.trips):
            names = [f'apple_{k}' for k in range(trip * args.apples, (trip + 1) * args.apples)]
            before = [f'apple_{k}' for k in range(trip * args.apples)]
            None if args.drive_only else fill(names, crates[3 * ((args.first + trip) % 4)])
            check.sleep(3.0)
            filled = [n for n in names if -0.26 < local(n)[0] < 0.17 and abs(local(n)[1]) < 0.27 and local(n)[2] > 0.13]
            begin, run, goal, answer, phases = check.now, DepotRun((0.0, 0.0), 0.0, carpet, in_crate=len(filled) or args.apples), None, None, []
            print(f'trip {trip + 1}: {len(filled)} apples in the crate', flush=True)
            while not run.done:
                now = check.now
                check.wait(lambda now=now: check.now > now, 60, 'no true pose')
                if check.now - begin > args.limit:
                    print('  trip stopped: too long', flush=True)
                    break
                v, w = run.step(flat(check.last['/localization/odom'].pose.pose), check.now)
                msg = Twist()
                msg.linear.x, msg.angular.z = float(v), float(w)
                drive.publish(msg)
                if v or w:
                    watch(before + names)
                if run.request and goal is None:
                    request = Unload.Goal(in_crate=run.request['in_crate'], again=run.request['again'])
                    request.spots = [Point(x=float(x), y=float(y)) for x, y in run.request['spots']]
                    request.laid = [Point(x=float(x), y=float(y)) for x, y in run.request['laid']]
                    truth, believed = flat(check.truth['base_footprint']), flat(check.last['/localization/odom'].pose.pose)
                    wrong = believed - truth
                    stops.append({'trip': trip + 1, 'truth': truth.round(4).tolist(), 'believed': believed.round(4).tolist()})
                    print(f'  {check.now - begin:.0f} s: stopped, {1000 * truth[1]:+.0f} mm beside the line, localization wrong by {1000 * wrong[0]:+.0f}, {1000 * wrong[1]:+.0f} mm '
                          f'and {math.degrees(math.remainder(wrong[2], 2 * math.pi)):+.1f} deg, {len(request.spots)} places', flush=True)
                    if args.drive_only:
                        some = min(len(request.spots), run.left)
                        run.on_arm_done(list(range(some)), run.left - some)
                        continue
                    goal = client.send_goal_async(request, feedback_callback=lambda m: phases.append((round(check.now, 2), m.feedback.phase, m.feedback.moved)))
                if goal is not None and goal.done() and answer is None:
                    answer = goal.result().get_result_async()
                if answer is not None and answer.done():
                    r = answer.result().result
                    print(f'  {check.now - begin:.0f} s: {r.moved} put down, {r.left} left, {r.dropped} dropped, {r.duration:.0f} s ({r.message})', flush=True)
                    run.on_arm_done(list(r.used), r.left, r.dropped, r.message)
                    goal = answer = None
                    at_rest.update({n: matrix(check.truth[n])[:3, 3] for n in names if local(n)[2] < 0.12})
            drive.publish(Twist())
            check.sleep(1.0)
            inside = [n for n in names if n in filled and local(n)[2] > 0.13 and local(n)[0] < 0.17]
            trips.append({'filled': len(filled), 'believed': run.moved, 'left_in_truth': len(inside), 'dropped': run.dropped, 'message': run.message,
                          'seconds': round(check.now - begin, 1), 'stops': run.stopped, 'phases': phases})
            print(f'  {check.now - begin:.0f} s: gone; {len(inside)} still in the crate', flush=True)
            for k, name in enumerate(inside):               # out of the way for the next trip
                msg = TransformStamped(child_frame_id=name)
                msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = -2.0, 0.15 * (trip * args.apples + k - count / 2), 0.08
                msg.transform.rotation.w = 1.0
                place.publish(msg)
            check.sleep(0.5)
        places = {n: matrix(check.truth[n])[:3, 3] for n in manifest}
    finally:
        check.stop()
    on_area = [n for n, p in places.items() if abs(p[0]) < AREA[0] and abs(p[1]) < AREA[1] and p[2] < 0.12]
    moved = {n: float(np.linalg.norm(places[n][:2] - at_rest[n][:2])) for n in at_rest}
    total = sum(t['filled'] for t in trips)
    # Distance of each apple to the nearest place of the carpet that was filled
    beside = [round(1000 * min(math.dist(places[n][:2], spot) for spot in carpet.laid)) for n in on_area] if carpet.laid else []
    result = {'on_area': len(on_area), 'apples': total, 'under_a_wheel': run_over, 'against_a_wheel': touched, 'nearest_wheel_m': round(nearest[0], 3), 'moved_after': {n: round(d, 3) for n, d in moved.items() if d > 0.02},
              'beside_place_mm': sorted(beside), 'trips': trips, 'stops': stops, 'places': {n: p.round(3).tolist() for n, p in places.items()},
              'options': {k: v for k, v in vars(args).items() if k != 'output'}}
    if args.drive_only:
        off = np.array([s['truth'] for s in stops])
        print(f'{len(stops)} stops: beside the line {np.round(1000 * off[:, 1]).tolist()} mm')
        return 0
    result['passed'] = len(on_area) >= 28 / 30 * total and not run_over
    check.save(result)
    print({k: v for k, v in result.items() if k not in ('trips', 'stops', 'places', 'options')})
    print(f"{'PASS' if result['passed'] else 'FAIL'}: {len(on_area)}/{total} apples on the area, {len(run_over)} under a wheel; seconds per trip {[t['seconds'] for t in trips]}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
