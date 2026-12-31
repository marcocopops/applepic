import math

import pytest

from applepic_mission.approach import ApproachParams, pick_error
from applepic_mission.bumps import BumpParams
from applepic_mission.coverage import CameraParams, camera_footprint, point_in_convex
from applepic_mission.depot import Carpet, DepotParams, on_area
from applepic_mission.mission import (
    ANCHOR, DONE, GOTO_BASE, GOTO_TREE, PICK, SEARCH, UNLOAD, Mission, MissionParams)
from applepic_navigation.controller import wrap_angle
from applepic_navigation.route import segment_clearance

TREES = [(4.0, 4.0), (10.0, 4.0)]
DEPOT = (0.0, 0.0)


def make_mission(**kw):
    # The times given to the bump tests below suppose an escape of 2 s.
    return Mission(TREES, DEPOT, MissionParams(**{'escape_time': 2.0, **kw}))


def at_search_point(m, tree=0, index=4):
    """Put the mission in SEARCH at a given search point, facing the trunk."""
    x, y = m.search_point(tree, index)
    yaw = math.atan2(TREES[tree][1] - y, TREES[tree][0] - x)
    m.step((x, y, yaw), 0.0)            # GOTO_TREE to the closest point = here -> SEARCH
    assert m.state == SEARCH
    return x, y, yaw


def confirm(m, xy, n=2):
    for i in range(n):
        m.on_detections([xy], stamp=float(i))


def test_starts_going_to_closest_search_point_of_first_tree():
    m = make_mission()
    v, w = m.step((0.0, 0.0, 0.0), 0.0)
    assert m.state == GOTO_TREE and m.tree == 0
    goal = m.path[-1]
    assert math.dist(goal, TREES[0]) == pytest.approx(m.p.search_radius)
    assert goal == m.search_point(0, 5)   # 225 deg: the side facing the depot


def test_arrival_starts_search_then_faces_and_looks():
    m = make_mission(look_time=1.0)
    x, y, _ = at_search_point(m)
    v, w = m.step((x, y, math.pi), 0.2)  # facing -x while the trunk is at +x: rotate
    assert m.phase == 'face' and v == 0.0 and abs(w) > 0
    yaw = math.atan2(TREES[0][1] - y, TREES[0][0] - x)
    m.step((x, y, yaw), 0.3)
    assert m.phase == 'look'
    m.step((x, y, yaw), 1.0)
    assert m.k == 0
    m.step((x, y, yaw), 1.4)             # look time over -> next search point
    assert m.state == SEARCH and m.k == 1 and m.phase == 'move'


def test_confirmed_apple_near_tree_triggers_pick_then_resumes_search():
    m = make_mission(coverage=False)
    x, y, yaw = at_search_point(m)       # index 4: west of the trunk, facing east
    apple = (TREES[0][0] - 1.0, TREES[0][1] + 0.15)
    confirm(m, apple, n=1)
    m.step((x, y, yaw), 0.2)
    assert m.state == SEARCH             # one view is not enough
    confirm(m, apple)
    v, w = m.step((x, y, yaw), 0.3)
    assert m.state == PICK and v > 0
    pose = in_front_of(apple)
    m.step(pose, 1.0)
    look_again(m, pose, apple, 1.0)
    assert m.arm.goal == pytest.approx(apple)
    m.on_pick_done(True, 10.0)
    assert m.state == SEARCH and m.phase == 'pause' and m.step(pose, 10.5) == (0.0, 0.0)
    m.step(pose, 11.1)
    assert m.k == 0 and m.phase == 'move'
    assert m.stats.picked == 1 and not m.tracker.confirmed()


def test_apples_of_other_trees_are_ignored():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    confirm(m, (x + 0.8, y - 2.5))       # > apple_radius from trunk 0
    m.step((x, y, yaw), 0.2)
    assert m.state == SEARCH


def test_apple_behind_trunk_is_not_approached():
    m = make_mission()
    x, y, yaw = at_search_point(m)       # (1.8, 4.0) facing the trunk at (4, 4)
    confirm(m, (4.5, 4.0))               # straight approach would drive through the trunk
    m.step((x, y, yaw), 0.2)
    assert m.state == SEARCH
    assert not m.approach_feasible(4.5, 4.0)
    assert m.approach_feasible(4.0 - 0.6, 4.0)


def in_front_of(apple):
    """Pose of a robot facing east with `apple` in the middle of the pick zone."""
    p = ApproachParams()
    return apple[0] - p.ahead, apple[1] - p.left, 0.0


def look_again(m, pose, apple, t):
    for i in range(12):
        m.on_detections([apple], t + 0.1 * i)
        m.step(pose, t + 0.1 * i)


def picking_mission(apple=(TREES[0][0] - 1.0, TREES[0][1]), **kw):
    """Mission whose arm is picking `apple` since t = 2.1."""
    m = make_mission(**kw)
    at_search_point(m)
    confirm(m, apple)
    m.step(m._pose, 0.5)
    assert m.state == PICK
    pose = in_front_of(apple)
    m.step(pose, 1.0)
    look_again(m, pose, apple, 1.0)
    assert m.arm.busy
    return m, pose, apple


def test_robot_does_not_move_while_the_arm_works():
    m, pose, apple = picking_mission()
    m.on_basket_full(True)
    m.on_bump(3.0)
    m.on_detections([(apple[0] + 0.5, apple[1])], 3.0)       # the apple in the gripper, seen on the ground
    assert m.step(pose, 3.0) == (0.0, 0.0) and m.state == PICK
    m.on_pick_done(True, 9.0)
    m.on_detections([(apple[0] + 0.5, apple[1])], 8.9)       # image taken before the arm was folded
    assert not m.tracker.tracks
    m.step(pose, 12.0)
    assert m.state == GOTO_BASE


def test_apple_position_is_refined_before_the_pick():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    apple = (TREES[0][0] - 1.0, TREES[0][1])
    confirm(m, (apple[0] + 0.05, apple[1]))
    pose = in_front_of((apple[0] + 0.05, apple[1]))
    m.step(pose, 0.5)
    look_again(m, pose, apple, 0.5)
    assert m.arm.goal == pytest.approx(apple)


def test_apple_seen_too_far_from_the_zone_is_approached_again():
    m = make_mission()
    at_search_point(m)
    apple = (TREES[0][0] - 1.0, TREES[0][1])
    confirm(m, apple)
    pose = in_front_of((apple[0] - 0.09, apple[1]))
    m.step(in_front_of(apple), 0.5)
    m.arm.look(0.5)
    look_again(m, pose, apple, 0.5)
    assert not m.arm.busy and m.step(pose, 1.8)[0] > 0.0


def test_apple_with_no_room_left_after_backing_off_is_left_for_another_side():
    """Seen in the realistic world (D46): the robot backed off to turn, then stopped 0.51 m from the trunk and got caught on it."""
    m = make_mission(coverage=False)
    at_search_point(m)
    pose, apple, t = (3.665, 4.552, -2.384), (3.93, 4.52), 1.0
    confirm(m, apple)
    nearest = 9.0
    m.step(pose, t)
    assert m.state == PICK                      # looked possible from there
    while m.state == PICK and t < 30.0:
        v, w = m.step(pose, t)
        x, y, yaw = pose
        pose, t = (x + 0.1 * v * math.cos(yaw), y + 0.1 * v * math.sin(yaw), yaw + 0.1 * w), t + 0.1
        nearest = min(nearest, math.dist(pose[:2], TREES[0]))
    assert m.state == SEARCH and 'no room' in m.stats.transitions[-1][2]
    assert nearest > 0.6 and m.tracker.confirmed()      # not turned against the trunk, and the apple is still wanted


def test_an_approach_is_not_stopped_beside_the_trunk():
    """Turning there would catch the robot on the trunk, driving on does not."""
    m = make_mission(coverage=False)
    at_search_point(m)
    pose, apple = (3.45, 2.80, 1.70), (3.27, 5.04)
    confirm(m, apple)
    m.step(pose, 1.0)
    assert m.state == PICK
    track = m.tracker.get(m.target)
    track.x += 0.30                             # seen from closer: now 0.4 m from the trunk on the way
    v, _ = m.step((3.58, 3.75, 1.50), 5.0)
    assert not m.approach_feasible(track.x, track.y, m.p.approach_slack)
    assert m.state == PICK and v > 0


def test_apple_no_longer_there_is_forgotten():
    m = make_mission()
    at_search_point(m)
    apple = (TREES[0][0] - 1.0, TREES[0][1])
    confirm(m, apple)
    pose = in_front_of(apple)
    m.step(pose, 0.5)
    m.step(pose, 2.0)
    assert m.state == PICK
    m.step(pose, 2.5)
    assert m.state == SEARCH and not m.tracker.tracks and m.stats.failed == 0


def test_missed_apple_is_tried_again_then_given_up():
    m, pose, apple = picking_mission(max_misses=2)
    m.on_pick_done(False, 10.0)
    assert m.state == SEARCH and m.stats.missed == 1 and m.stats.failed == 0
    confirm_at = [10.1, 10.2]
    for t in confirm_at:
        m.on_detections([apple], t)
    m.step(pose, 10.3)
    assert m.state == PICK
    m.step(pose, 10.4)
    look_again(m, pose, apple, 10.4)
    m.on_pick_done(False, 20.0)
    assert m.stats.missed == 2 and m.stats.failed == 1
    m.on_detections([apple], 20.1)
    m.on_detections([apple], 20.2)
    assert not m.tracker.confirmed()


def test_basket_full_goes_to_base_unloads_and_returns_to_same_tree():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    m.on_basket_full(True)
    m.step((x, y, yaw), 0.5)
    assert m.state == GOTO_BASE and m.resume_tree
    m.step((0.0, 0.0, 0.0), 1.0)
    assert m.state == UNLOAD and m.unload_requested
    m.on_unloaded(10)
    assert m.state == GOTO_TREE and m.tree == 0 and not m.unload_requested
    assert m.stats.unloaded == 10 and m.stats.loops_done == 0


def test_end_of_loop_goes_to_base_then_done():
    m = make_mission(loops=1, search_points=1, look_time=0.5)
    pose, t = (0.0, 0.0, 0.0), 0.0
    while m.state != GOTO_BASE and t < 100.0:
        if m.path:                       # teleport along the planned path
            pose = (*m.path[0], pose[2])
        elif m.state == SEARCH and m.phase == 'face':
            pose = (pose[0], pose[1], m.order[m.k][2])
        m.step(pose, t)
        t += 0.1
    assert m.state == GOTO_BASE and not m.resume_tree
    assert m.stats.trees_searched == len(TREES)
    assert [s for s, _, _ in m.stats.transitions] == [
        GOTO_TREE, SEARCH, GOTO_TREE, SEARCH, GOTO_BASE]
    while m.path:
        m.step((*m.path[0], 0.0), t)
        t += 0.1
    m.step((0.0, 0.0, 0.0), t)
    assert m.state == UNLOAD
    m.on_unloaded(0)
    assert m.state == DONE and m.stats.loops_done == 1
    assert m.step((0.0, 0.0, 0.0), t + 1.0) == (0.0, 0.0)


def cover_all(m, tree=0):
    grid = m.grid(tree)
    grid.bearings = [[0.0]] * len(grid.cells)


def test_covered_tree_is_left_right_after_arrival():
    m = make_mission()
    m.step((0.0, 0.0, 0.0), 0.0)
    cover_all(m)
    x, y = m.path[-1]
    m.step((x, y, 0.0), 0.1)                 # arrival at tree 0: nothing left to see
    assert m.state == GOTO_TREE and m.tree == 1
    assert [s for s, _, _ in m.stats.transitions] == [GOTO_TREE, SEARCH, GOTO_TREE]


def test_known_apple_keeps_the_search_going_despite_coverage():
    m = make_mission()
    x, y, yaw = at_search_point(m)           # west of the trunk
    m.on_detections([(4.5, 4.0)], 0.1)       # seen once, behind the trunk
    cover_all(m)
    m.step((x, y, yaw), 0.2)
    m.step((x, y, yaw), 1.5)                 # look over
    assert m.state == SEARCH and m.tree == 0 and m.k == 1


def test_search_points_already_seen_are_skipped():
    m = make_mission()
    x, y, yaw = at_search_point(m)           # order: 4, 5, 6, ...
    m.grid(0).mark(m.order[1])               # the next point has nothing new to show
    m.step((x, y, yaw), 0.2)
    m.step((x, y, yaw), 1.5)
    assert m.state == SEARCH and m.k == 2 and m.phase == 'move'
    assert m.path[-1] == pytest.approx(m.search_point(0, 6))


def test_fill_in_view_added_when_circle_done_but_ground_unseen():
    m = make_mission(search_points=1)
    x, y, yaw = at_search_point(m, index=0)
    m.step((x, y, yaw), 0.2)
    m.step((x, y, yaw), 1.5)                 # single point looked at: ground mostly unseen
    assert m.state == SEARCH and m.tree == 0 and m.fill_ins == 1 and m.k == 1
    fx, fy, fyaw = m.order[1]
    r = math.dist((fx, fy), TREES[0])
    assert m.p.circle_clearance < r <= m.p.search_radius + m.p.fill_in_radial + 1e-9
    assert m.grid(0).gain(m.order[1]) >= m.p.fill_in_gain


def test_coverage_resets_on_a_new_loop():
    m = make_mission(loops=2)
    m.step((0.0, 0.0, 0.0), 0.0)
    cover_all(m)
    m._enter_goto_base(resume=False)
    m.step((0.0, 0.0, 0.0), 0.1)
    m.on_unloaded(0)
    assert m.state == GOTO_TREE and m.grid(0).fraction == 0.0


def test_new_loop_when_loops_not_reached():
    m = make_mission(loops=2)
    m.step((0.0, 0.0, 0.0), 0.0)
    m._enter_goto_base(resume=False)
    m.step((0.0, 0.0, 0.0), 0.1)
    m.on_unloaded(0)
    assert m.state == GOTO_TREE and m.tree == 0 and m.stats.loops_done == 1


# Fake detector: the real camera footprint, a bit larger than the one the mission plans with. In front of the crate, the camera
# sees the ground from 0.30 m.
FOOTPRINT = camera_footprint(CameraParams(margin=0.95, near=0.30))


def _visible(pose, apple, footprint=FOOTPRINT):
    x, y, yaw = pose
    dx, dy = apple[0] - x, apple[1] - y
    return point_in_convex(footprint, dx * math.cos(yaw) + dy * math.sin(yaw),
                           -dx * math.sin(yaw) + dy * math.cos(yaw))


FRONT, REAR, HALF = BumpParams.bump_front, BumpParams.bump_rear, BumpParams.bump_half_width


def _chassis_hits(pose, crates):
    """True if the chassis rectangle overlaps one of the square crates (x, y, half side)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + lon * c - lat * s, y + lon * s + lat * c)
               for lon in (-REAR, FRONT) for lat in (-HALF, HALF)]
    for cx, cy, half in crates:
        # Separating axes: those of the crate, then those of the chassis.
        if (min(p[0] for p in corners) > cx + half or max(p[0] for p in corners) < cx - half
                or min(p[1] for p in corners) > cy + half or max(p[1] for p in corners) < cy - half):
            continue
        square = [(cx + i * half, cy + j * half) for i in (-1, 1) for j in (-1, 1)]
        lons = [(px - x) * c + (py - y) * s for px, py in square]
        lats = [-(px - x) * s + (py - y) * c for px, py in square]
        if min(lons) <= FRONT and max(lons) >= -REAR and min(lats) <= HALF and max(lats) >= -HALF:
            return True
    return False


class FakeBasket:
    def __init__(self, capacity):
        self.capacity, self.count, self.total_unloaded = capacity, 0, 0

    def unload(self):
        n, self.count = self.count, 0
        self.total_unloaded += n
        return n


def run_world(apples, trees=TREES, capacity=10, max_time=3000.0, dt=0.1, footprint=FOOTPRINT,
              crates=(), miss=(), carpet=None, stuck=0, **params):
    """Unicycle robot + fake detector + fake arm driven by the mission until DONE.

    The arm takes 13 s, and picks an apple less than 3 cm from the place it was given. It misses its picks number
    `miss` and pushes the apple 25 cm away. `crates` are unknown to the mission: they block the robot, which only feels
    the bump. With a `carpet` the arm empties the crate itself, but for the last `stuck` apples of the first trip.
    """
    m = Mission(trees, DEPOT, MissionParams(loops=1, capacity=capacity if carpet else 0, **params), carpet=carpet)
    basket = FakeBasket(capacity)
    remaining = dict(apples)
    pose, t, min_trunk = (0.0, 0.0, 0.0), 0.0, math.inf
    arm_since, picks = None, 0
    while m.state != DONE and t < max_time:
        m.on_detections([xy for xy in remaining.values() if _visible(pose, xy, footprint)], t)
        v, w = m.step(pose, t)
        if m.unload_requested:
            m.on_unloaded(basket.unload())
            m.on_basket_full(False)
        run = m.depot_run
        if run is not None and run.request:
            assert m.state == UNLOAD and (v, w) == (0.0, 0.0) and run.request['in_crate'] == basket.count
            used = list(range(min(len(run.request['spots']), basket.count - stuck)))
            basket.count -= len(used)
            basket.total_unloaded += len(used)
            run.on_arm_done(used, basket.count)
            if basket.count == stuck:
                stuck = 0
        if m.arm.busy:
            assert (v, w) == (0.0, 0.0)
            arm_since = t if arm_since is None else arm_since
            if t - arm_since > 13.0:
                assert pick_error(*pose, *m.arm.goal) < 0.08        # still in the pick zone
                name = min(remaining, key=lambda n: math.dist(remaining[n], m.arm.goal))
                assert math.dist(remaining[name], m.arm.goal) < 0.03
                if picks in miss:
                    remaining[name] = (remaining[name][0] + 0.25, remaining[name][1])
                else:
                    remaining.pop(name)
                    basket.count += 1
                m.on_pick_done(picks not in miss, t)
                if carpet is None:
                    m.on_basket_full(basket.count >= capacity)
                arm_since, picks = None, picks + 1
        x, y, yaw = pose
        moved = (x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap_angle(yaw + w * dt))
        if _chassis_hits(moved, crates):
            m.on_bump(t)
        else:
            pose = moved
        min_trunk = min(min_trunk, min(math.dist(pose[:2], tr) for tr in trees))
        t += dt
    return m, basket, remaining, t, min_trunk


def ring_apples(trees, per_tree=6, seed=0):
    import random
    rng = random.Random(seed)
    apples = {}
    for i, (tx, ty) in enumerate(trees):
        for j in range(per_tree):
            r, a = rng.uniform(0.45, 1.6), rng.uniform(0, 2 * math.pi)
            apples[f'apple_t{i}_{j}'] = (tx + r * math.cos(a), ty + r * math.sin(a))
    return apples


def test_full_mission_picks_and_unloads_all_apples():
    apples = ring_apples(TREES, per_tree=6)
    m, basket, remaining, t, min_trunk = run_world(apples, capacity=20)
    assert m.state == DONE, f'stuck in {m.state} at t={t:.0f}'
    assert not remaining
    assert basket.total_unloaded == len(apples) == m.stats.unloaded
    assert min_trunk > 0.44


def test_full_mission_finds_again_the_apples_the_arm_pushed():
    apples = ring_apples(TREES, per_tree=6)
    m, basket, remaining, t, _ = run_world(apples, capacity=20, miss=(1, 4, 5))
    assert m.state == DONE and not remaining and m.stats.missed == 3 and m.stats.failed == 0


def test_full_mission_with_small_basket_unloads_mid_loop():
    apples = ring_apples(TREES, per_tree=6, seed=3)
    m, basket, remaining, t, _ = run_world(apples, capacity=4)
    assert m.state == DONE, f'stuck in {m.state} at t={t:.0f}'
    assert not remaining and basket.total_unloaded == len(apples)
    unloads = [s for s, _, _ in m.stats.transitions if s == UNLOAD]
    assert len(unloads) >= 3


def test_full_mission_where_the_arm_empties_the_crate():
    apples = ring_apples(TREES, per_tree=6, seed=3)
    carpet = Carpet()
    m, basket, remaining, t, _ = run_world(apples, carpet=carpet, capacity=5, stuck=2, max_time=5000.0)
    assert m.state == DONE and not remaining and m.stats.unloaded == basket.total_unloaded == len(apples) == len(carpet.laid)
    assert m.carried == 0 and len([s for s, _, _ in m.stats.transitions if s == UNLOAD]) == 3
    assert all(on_area(DEPOT, (x, y, 0.04)) for x, y in carpet.laid)
    assert not on_area(DEPOT, (DepotParams.size[0], 0.0, 0.04)) and not on_area(DEPOT, (0.0, 0.0, 0.2))


def test_mission_ends_when_the_arm_cannot_empty_a_full_crate():
    m = Mission(TREES, DEPOT, MissionParams(capacity=3), carpet=Carpet())
    x, y, yaw = at_search_point(m)
    m.carried, m.basket_full = 3, True
    m.step((x, y, yaw), 0.5)
    m.step((1.85, 0.0, math.pi), 1.0)
    m.depot_run.phase, m.depot_run.left = 'leave', 3
    m.step((1.85, 0.0, math.pi), 1.1)
    m.step((1.85, 0.0, math.pi), 1.2)
    assert m.state == DONE and m.carried == 3 and m.stats.unloaded == 0


def test_full_mission_on_generated_orchard():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'applepic_gazebo', 'worlds',
                        'orchard_apples.yaml')
    with open(path) as f:
        manifest = yaml.safe_load(f)
    trees = [tuple(t) for t in manifest['trees']]
    apples = {a['name']: (a['x'], a['y']) for a in manifest['apples']}
    m, basket, remaining, t, min_trunk = run_world(apples, trees=trees, capacity=10,
                                                    max_time=3000.0)
    assert m.state == DONE, f'stuck in {m.state} at t={t:.0f}'
    assert not remaining and basket.total_unloaded == len(apples)
    assert min_trunk > 0.44


def test_coverage_search_is_faster_and_misses_nothing():
    trees = [(4.0, 4.0), (10.0, 4.0), (10.0, 10.0)]
    driving = {True: 0.0, False: 0.0}
    for seed in range(3):
        apples = ring_apples(trees, per_tree=6, seed=seed)
        for coverage in driving:
            m, _, remaining, t, _ = run_world(apples, trees=trees, capacity=20, coverage=coverage)
            assert m.state == DONE and not remaining, f'seed {seed}: {len(remaining)} left'
            driving[coverage] += t - 13.0 * len(apples)       # the arm takes the same time in both
    assert driving[True] < 0.95 * driving[False], driving


@pytest.mark.parametrize('seed', [1, 6, 11, 2024])
def test_strict_detector_misses_nothing_on_generated_orchards(seed):
    # Seeds where the camera never saw some apples near the trunk or at the ring edge (session 11),
    # with a fake detector that sees the footprint the mission plans with, and the apple in front of the arm.
    orchard = pytest.importorskip('applepic_gazebo.orchard')
    import os
    cfg = orchard.load_config(os.path.join(os.path.dirname(__file__), '..', '..',
                                           'applepic_gazebo', 'config', 'orchard.yaml'))
    cfg['seed'] = seed
    apples = {a.name: (a.x, a.y) for a in orchard.generate_apples(cfg)}
    m, basket, remaining, t, _ = run_world(apples, trees=[tuple(t) for t in cfg['trees']],
                                           max_time=3000.0, footprint=camera_footprint(CameraParams(near=0.30)))
    assert m.state == DONE and not remaining, f'{sorted(remaining)} left'


def _anchoring_mission(**kw):
    m = make_mission(anchor=True, **kw)
    x, y = m.search_point(0, 4)
    m.step((x, y, 0.0), 0.0)
    assert m.state == ANCHOR
    return m, x, y


def test_anchor_creeps_to_the_trunk_until_a_fix():
    m, x, y = _anchoring_mission()
    v, w = m.step((x, y, 0.8), 0.1)        # not facing the trunk: turn first
    assert v == 0.0 and w < 0.0
    v, w = m.step((x, y, 0.0), 0.2)
    assert v == m.p.anchor_speed and w == 0.0
    m.on_trunk_fix()
    m.step((x + 0.3, y, 0.0), 0.3)
    assert m.state == SEARCH and m.stats.transitions[-1][2] == 'trunk fix'


def test_anchor_gives_up_after_the_longest_creep():
    m, x, y = _anchoring_mission()
    m.step((x, y, 0.0), 0.1)
    x += m.p.anchor_travel + 0.01
    v, w = m.step((x, y, 0.0), 0.2)      # creep over: look to one side, then the other
    assert m.state == ANCHOR and v == 0.0 and w > 0.0
    v, w = m.step((x, y, m.p.anchor_scan), 0.3)
    assert m.state == ANCHOR and w < 0.0
    m.step((x, y, -m.p.anchor_scan), 0.4)
    assert m.state == SEARCH and m.stats.transitions[-1][2] == 'no trunk fix'


def test_anchor_stops_near_the_estimated_trunk_and_on_a_full_basket():
    m, x, y = _anchoring_mission(anchor_travel=5.0)
    m.step((x, y, 0.0), 0.1)
    v, w = m.step((TREES[0][0] - m.p.anchor_stop + 0.01, TREES[0][1], 0.0), 0.2)
    assert m.state == ANCHOR and v == 0.0 and w != 0.0
    m, x, y = _anchoring_mission()
    m.on_basket_full(True)
    m.step((x, y, 0.0), 0.1)
    assert m.state == GOTO_BASE


def test_apple_seen_once_gets_one_view_aimed_at_it_before_leaving():
    m = make_mission(coverage=False)
    x, y, yaw = at_search_point(m)
    m.k = len(m.order) - 1
    apple = (TREES[0][0] + 1.2, TREES[0][1] + 0.5)
    m.on_detections([apple], stamp=0.0)         # one view only, never confirmed
    m.phase, m.look_until = 'look', 0.0
    m.step((x, y, yaw), 1.0)
    assert m.state == SEARCH and m.k == len(m.order) - 1 and m.phase == 'move'
    view = m.order[-1]
    mid = (view[0] + m.p.relook_ahead * math.cos(view[2]),
           view[1] + m.p.relook_ahead * math.sin(view[2]))
    assert math.dist(mid, apple) < 0.5
    # Still not confirmed after that view: the tree is left, the view is not requested twice.
    m.phase, m.look_until = 'look', 0.0
    m.step((x, y, yaw), 2.0)
    assert m.state == GOTO_TREE and m.tree == 1


def test_bump_backs_up_then_skips_the_search_view():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    k = m.k
    m.on_bump(1.0)
    v, w = m.step((x, y, yaw), 1.0)
    assert v < 0.0 and w == 0.0 and m.stats.bumps == 1
    assert m.step((x, y, yaw), 2.0)[0] < 0.0
    m.step(_backed((x, y, yaw)), 3.5)   # free again
    assert m.state == SEARCH and m.k > k and m.stats.bumps == 1


def test_bump_drives_forward_when_still_blocked_behind():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    m.on_bump(1.0)
    assert m.step((x, y, yaw), 1.0)[0] < 0.0
    m.on_bump(3.0)
    assert m.step((x, y, yaw), 3.1)[0] > 0.0
    assert m.stats.bumps == 1


def test_bump_during_pick_gives_up_the_apple():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    confirm(m, (x + 0.8, y))
    m.step((x, y, yaw), 0.5)
    assert m.state == PICK
    target = m.target
    near_trunk = (TREES[0][0] - 0.45, TREES[0][1], 0.0)
    m.on_bump(1.0)
    m.step(near_trunk, 1.0)
    m.step(_backed(near_trunk), 3.5)
    assert m.state == SEARCH and m.stats.failed == 1 and not m.obstacles
    assert m.tracker.get(target).state == 'failed'


def test_old_contact_does_not_trigger_an_escape():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    m.on_bump(1.0)
    m.step((x, y, yaw), 5.0)
    assert m.stats.bumps == 0


def test_search_view_not_reached_in_time_is_skipped():
    m = make_mission(coverage=False)
    x, y, yaw = at_search_point(m)
    far = (x + 1.0, y, yaw)
    m.k, m.phase = 0, None
    m._start_move()
    m.path = [(x + 5.0, y)]
    m.step(far, 1.0)
    assert m.k == 0
    m.step(far, 1.0 + m.p.view_timeout + 0.1)
    assert m.k == 1 and m.phase == 'move'


def _backed(pose, d=0.4):
    """`pose` after a free escape backwards."""
    return pose[0] - d * math.cos(pose[2]), pose[1] - d * math.sin(pose[2]), pose[2]


def _moving_bump(m, pose, now, v=0.3):
    """The robot driving at speed `v` hits something at time `now`, then backs away freely."""
    m.last_v = v
    m.on_bump(now)
    assert m.step(pose, now)[0] != 0.0
    m.step(_backed(pose), now + 2.5)


def test_bump_away_from_trunks_remembers_the_contact_ahead_of_the_robot():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    pose = (x + 3.0, y, 0.0)
    _moving_bump(m, pose, 1.0)
    assert m.obstacles[0] == pytest.approx((pose[0] + m.p.bump_front, pose[1]))
    assert sorted(o[1] for o in m.obstacles) == pytest.approx(
        [pose[1] - m.p.bump_half_width, pose[1], pose[1] + m.p.bump_half_width])
    assert m.stats.obstacles == 1


def test_bump_while_reversing_is_behind_and_pivot_records_nothing():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    _moving_bump(m, (x + 3.0, y, 0.0), 1.0, v=-0.2)
    assert m.obstacles[0] == pytest.approx((x + 3.0 - m.p.bump_rear, y))
    _moving_bump(m, (x + 5.0, y, 0.0), 5.0, v=0.0)
    assert m.stats.obstacles == 1 and len(m.obstacles) == 3


def test_bump_on_a_trunk_is_not_an_obstacle():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    tx, ty = TREES[0]
    _moving_bump(m, (tx - 0.5, ty, 0.0), 1.0)
    assert m.obstacles == [] and m.stats.bumps == 1


def test_repeated_contact_at_the_same_place_counts_once():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    _moving_bump(m, (x + 3.0, y, 0.0), 1.0)
    _moving_bump(m, (x + 3.05, y, 0.0), 5.0)
    assert m.stats.obstacles == 1 and m.stats.bumps == 2


def test_paths_go_around_a_known_obstacle():
    m = make_mission()
    m.step((0.0, 0.0, 0.0), 0.0)
    target = m.path[-1]
    middle = (target[0] / 2, target[1] / 2)
    m.obstacles.append(middle)
    m._enter_goto_tree()
    assert segment_clearance((0.0, 0.0), m.path[0], [middle]) >= 0.69
    assert m.path[-1] == pytest.approx(target)
    assert len(m.path) > 1


def test_bump_on_the_way_to_a_search_view_retries_it_once_around_the_contact():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    k = m.k
    goal = m.order[k][:2]
    _moving_bump(m, (goal[0] - 2.0, goal[1], 0.0), 1.0)
    m.step((goal[0] - 2.0, goal[1], 0.0), 3.5)
    assert m.state == SEARCH and m.k == k and m.stats.obstacles == 1
    _moving_bump(m, (goal[0] - 1.0, goal[1], 0.0), 5.0)
    m.step((goal[0] - 1.0, goal[1], 0.0), 7.5)
    assert m.k > k


def test_view_next_to_a_known_obstacle_is_dropped():
    m = make_mission(coverage=False)
    x, y, yaw = at_search_point(m)
    next_view = m.order[m.k + 1]
    m.obstacles.append(next_view[:2])
    m.k += 1
    assert not m.views.skip_covered(m.tree)
    assert m.order[m.k] != next_view


def test_blocked_search_point_is_not_the_entry_of_a_tree():
    m = make_mission()
    m._pose = (0.0, 0.0, 0.0)
    entry = m.views.closest_index(0, (0.0, 0.0))
    m.obstacles.append(m.search_point(0, entry))
    assert m.views.closest_index(0, (0.0, 0.0)) != entry


def test_apple_kept_after_a_first_bump_then_given_up():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    confirm(m, (x + 0.8, y))
    m.step((x, y, yaw), 0.5)
    assert m.state == PICK
    target = m.target
    far = (x + 3.0, y, 0.0)
    _moving_bump(m, far, 1.0)
    m.step(far, 3.5)
    assert m.tracker.get(target).state == 'active' and m.stats.failed == 0
    m.state, m.target, m.target_since = PICK, target, 4.0
    _moving_bump(m, far, 5.0)
    m.step(far, 7.5)
    assert m.tracker.get(target).state == 'failed' and m.stats.failed == 1


def test_apple_behind_a_known_obstacle_is_not_approached_from_here():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    assert m.approach_feasible(x, y - 2.0)
    m.obstacles.append((x, y - 0.8))
    assert not m.approach_feasible(x, y - 2.0)


def test_obstacles_follow_the_map_shift():
    m = make_mission()
    m.obstacles.append((1.0, 2.0))
    m.on_map_shift(lambda p: (p[0] + 0.5, p[1]))
    assert m.obstacles == [(1.5, 2.0)]


def _bump_until_tree_changes(m, pose, t):
    tree = m.tree
    while m.tree == tree and m.state == GOTO_TREE:
        _moving_bump(m, pose, t)
        m.step(pose, t + 3.5)
        t += 5.0
    return t


def test_tree_out_of_reach_is_put_off_to_the_end_of_the_loop_then_left_out():
    trees = [(4.0, 4.0), (10.0, 4.0), (16.0, 4.0)]
    m = Mission(trees, DEPOT, MissionParams(loops=1, max_goto_bumps=2))
    pose = (0.0, 0.0, 0.0)
    m.step(pose, 0.0)
    t = _bump_until_tree_changes(m, pose, 1.0)
    assert m.tree == 1 and m.stats.trees_skipped == 0 and m.put_off == [0]
    t = _bump_until_tree_changes(m, pose, t)
    assert m.tree == 2 and m.put_off == [0, 1]
    t = _bump_until_tree_changes(m, pose, t)
    assert m.tree == 0 and m.put_off == [1, 2] and m.stats.trees_skipped == 0
    t = _bump_until_tree_changes(m, pose, t)
    assert m.tree == 1 and m.stats.trees_skipped == 1
    t = _bump_until_tree_changes(m, pose, t)
    assert m.tree == 2 and m.stats.trees_skipped == 2
    _bump_until_tree_changes(m, pose, t)
    assert m.state == GOTO_BASE and m.stats.trees_skipped == 3


def test_loop_goes_on_after_the_tree_it_had_reached_when_a_put_off_tree_is_done():
    m = Mission([(4.0, 4.0), (10.0, 4.0), (16.0, 4.0)], DEPOT, MissionParams(loops=1, max_goto_bumps=2))
    pose = (0.0, 0.0, 0.0)
    m.step(pose, 0.0)
    _bump_until_tree_changes(m, pose, 1.0)
    assert m.tree == 1
    m._next_tree()
    assert m.tree == 2
    m._next_tree()
    assert m.tree == 0 and m.put_off == []
    m._next_tree()
    assert m.state == GOTO_BASE


def test_full_mission_goes_around_unknown_crates():
    apples = ring_apples(TREES)
    # One crate on the way to the first tree, one on a search point of the second.
    tx, ty = TREES[1]
    crates = [(TREES[0][0] / 2, TREES[0][1] / 2, 0.25), (tx, ty - 1.9, 0.2)]
    crates = [c for c in crates if all(_clear(c, a) for a in apples.values())]
    assert crates
    m, basket, remaining, t, _ = run_world(apples, crates=crates, max_time=4000.0)
    assert m.state == DONE and not remaining
    assert m.stats.bumps >= 1 and m.stats.obstacles >= 1


def _clear(crate, apple):
    return max(abs(apple[0] - crate[0]), abs(apple[1] - crate[1])) > crate[2] + 0.1


def test_robot_blocked_both_ways_ends_up_pivoting():
    m = make_mission()
    x, y, yaw = at_search_point(m)
    m.on_bump(1.0)
    m.step((x, y, yaw), 1.0)
    m.on_bump(3.0)
    assert m.step((x, y, yaw), 3.1)[0] > 0.0
    m.on_bump(5.2)
    v, w = m.step((x, y, yaw), 5.3)
    assert v == 0.0 and w != 0.0


def _wall(n):
    """Diagonal wall of 2 n + 1 crates across the straight way from the depot to (4, 4)."""
    return [(1.0 + 0.2 * i, 1.8 - 0.2 * i, 0.15) for i in range(-n, n + 1)]


def test_full_mission_gets_past_a_long_wall():
    trees = [(4.0, 4.0)]
    apples = ring_apples(trees, per_tree=3)
    m, basket, remaining, t, _ = run_world(apples, trees=trees, crates=_wall(5), max_time=3000.0)
    assert m.state == DONE and not remaining
    assert m.stats.bumps >= 2 and m.stats.trees_skipped == 0


def test_long_wall_costs_few_bumps():
    trees = [(4.0, 4.0)]
    apples = ring_apples(trees, per_tree=3)
    m, basket, remaining, t, _ = run_world(apples, trees=trees, crates=_wall(8), max_time=3000.0)
    assert m.state == DONE and not remaining
    assert m.stats.bumps <= 6 and m.stats.trees_skipped == 0


def test_tree_walled_in_is_left_out_and_the_mission_ends():
    trees = [(4.0, 4.0)]
    apples = ring_apples(trees, per_tree=3)
    # Ring of crates, 3 m around the trunk.
    crates = [(4.0 + 3.0 * math.cos(i * 0.1), 4.0 + 3.0 * math.sin(i * 0.1), 0.15) for i in range(63)]
    m, basket, remaining, t, _ = run_world(apples, trees=trees, crates=crates, max_time=4000.0)
    assert m.state == DONE and m.stats.trees_skipped == 1 and len(remaining) == 3
