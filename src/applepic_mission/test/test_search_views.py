import math

from applepic_mission.anchor import AnchorParams, TrunkAnchor
from applepic_mission.apple_tracker import AppleTracker
from applepic_mission.mission import MissionParams
from applepic_mission.search_views import SearchParams, SearchViews

TREES = [(4.0, 4.0)]


def make_views(blocked=lambda xy: False, **kw):
    return SearchViews(SearchParams(**kw), TREES, AppleTracker(), blocked)


def test_circle_starts_at_the_closest_point_and_faces_the_trunk():
    v = make_views()
    v.start(0, (0.0, 4.0))
    assert len(v.order) == 8 and math.dist(v.current[:2], (2.1, 4.0)) < 1e-9
    for x, y, yaw in v.order:
        assert math.dist((x + 1.9 * math.cos(yaw), y + 1.9 * math.sin(yaw)), TREES[0]) < 1e-9


def test_blocked_and_already_covered_views_are_skipped():
    v = make_views(blocked=lambda xy: math.dist(xy[:2], (2.1, 4.0)) < 0.5)
    assert v.closest_index(0, (0.0, 4.0)) != 4
    v = make_views()
    v.start(0, (0.0, 4.0))
    v.grid(0).mark(v.order[0])
    assert not v.skip_covered(0) and v.k == 1


def test_tree_is_finished_once_its_ground_is_seen_unless_an_apple_is_pending():
    v = make_views()
    v.start(0, (0.0, 4.0))
    v.grid(0).bearings = [[0.0]] * len(v.grid(0).cells)
    v.tracker.update([(4.0, 5.0)])
    assert not v.skip_covered(0) and '0x1@(4.00, 5.00)' in v.leave_note(0)
    v.tracker.remove(0)
    assert v.skip_covered(0) and v.leave_note(0) == 'left tree 0, coverage 1.00'


def test_anchor_faces_creeps_then_gives_up_or_stops_on_a_fix():
    a = TrunkAnchor(MissionParams(**vars(AnchorParams(anchor=True))))
    assert a.step((2.0, 4.0, math.pi / 2), TREES[0])[1] < 0
    assert a.step((2.0, 4.0, 0.0), TREES[0]) == (0.2, 0.0)
    assert a.step((3.4, 4.0, 0.0), TREES[0])[1] > 0      # creep over: look to the left
    assert a.step((3.4, 4.0, 0.8), TREES[0])[1] < 0      # then to the right
    assert a.step((3.4, 4.0, -0.8), TREES[0]) is None and not a.fixed
    a.start()
    a.fixed = True
    assert a.step((2.0, 4.0, 0.0), TREES[0]) is None
