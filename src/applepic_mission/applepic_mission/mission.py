"""Pure-Python mission state machine for the apple picking robot (no rclpy).

States and transitions:

    GOTO_TREE --arrived--> [ANCHOR --trunk fix or nothing seen-->] SEARCH --feasible confirmed apple--> PICK --picked/failed--> SEARCH
    SEARCH --all search points looked at--> GOTO_TREE (next tree) or GOTO_BASE (end of loop)
    any working state --basket full--> GOTO_BASE (then back to the same tree)
    GOTO_BASE --arrived--> UNLOAD --unloaded--> GOTO_TREE (resume / new loop) or DONE

SEARCH visits the views chosen by `search_views.SearchViews`: at each one the robot faces the trunk
and looks for `look_time` s. Apples (fused by an AppleTracker) within `apple_radius` of the trunk are
picked nearest first, provided the straight approach keeps the base away from the trunk.

ANCHOR (optional, for a coarse GPS) gets a trunk fix before the search, see `anchor.TrunkAnchor`.

A bump interrupts any moving state: `bumps.BumpEscape` drives the robot away and remembers unknown
obstacles; every move plans around them. The robot then gives up what it was doing (apple, search
view), or tries it once more if it hit an unknown obstacle. A tree still not reached after
`max_goto_bumps` bumps is put off to the end of the loop, then left out (`bumps.TreeTour`).

`step(pose, now)` returns the velocity command for the current state; the caller feeds events
with `on_detections`, `on_picked`, `on_bump`, `on_basket_full` and `on_unloaded`, and calls the unload
service while `unload_requested` is set.
"""
import math
from dataclasses import dataclass, field
from operator import attrgetter

from applepic_mission.anchor import AnchorParams, TrunkAnchor
from applepic_mission.apple_tracker import AppleTracker
from applepic_mission.approach import (
    ApproachParams, ClearanceParams, approach_command, approach_is_clear, approach_stop)
from applepic_mission.bumps import BumpEscape, BumpParams, TreeTour
from applepic_mission.motion import FaceParams, face_rate, follow_path
from applepic_mission.search_views import SearchParams, SearchViews
from applepic_navigation.controller import ControllerParams
from applepic_navigation.route import plan_path

GOTO_TREE = 'GOTO_TREE'
ANCHOR = 'ANCHOR'
SEARCH = 'SEARCH'
PICK = 'PICK'
GOTO_BASE = 'GOTO_BASE'
UNLOAD = 'UNLOAD'
DONE = 'DONE'


@dataclass
class MissionParams(SearchParams, BumpParams, AnchorParams, FaceParams, ClearanceParams):
    look_time: float = 1.0          # s, stopped facing the trunk at each search point
    travel_clearance: float = 1.9   # m, distance kept from trunks when travelling between trees
    approach_timeout: float = 30.0  # s, give up an apple not reached in time
    pick_timeout: float = 3.0       # s, give up an apple reached but not picked
    pick_gate: float = 0.2          # m, match a reported pick to a track
    loops: int = 1                  # 0 = forever
    view_timeout: float = 40.0      # s, give up a search view not reached in time


@dataclass
class MissionStats:
    picked: int = 0
    failed: int = 0
    unloaded: int = 0
    loops_done: int = 0
    trees_searched: int = 0
    bumps: int = 0
    obstacles: int = 0
    trees_skipped: int = 0
    transitions: list = field(default_factory=list)


class Mission:

    def __init__(self, trees, depot, params=None, nav=None, approach=None, tracker=None,
                 camera=None):
        self.trees = [tuple(t) for t in trees]
        self.depot = tuple(depot)
        self.p = params or MissionParams()
        self.nav = nav or ControllerParams()
        self.approach = approach or ApproachParams()
        self.tracker = tracker or AppleTracker()
        self.stats = MissionStats()
        self.bumps = BumpEscape(self.p, self.trees, self.p.max_face_rate / 2)
        self.views = SearchViews(self.p, self.trees, self.tracker, self.bumps.blocked, camera)
        self.tour = TreeTour(len(self.trees))
        self.anchor = TrunkAnchor(self.p)
        self.state = None
        self.path = []              # pending (x, y) waypoints of the current move
        self.basket_full = False
        self.resume_tree = False    # unloading because the basket was full mid-loop
        self.unload_requested = False
        self.carried = 0            # apples picked since the last unload
        # SEARCH bookkeeping
        self.phase = None           # move | face | look
        self.look_until = None
        self.move_since = None
        self.last_v = 0.0
        self.goto_bumps = 0         # bumps since the last arrival
        # PICK bookkeeping
        self.target = self.target_since = self.reached_since = None
        self._pose = None

    # ---------------------------------------------------------------- events

    def on_detections(self, points, stamp=0.0):
        self.tracker.update(points, stamp)

    def on_basket_full(self, full):
        self.basket_full = bool(full)

    def on_map_shift(self, fn):
        """The localization moved the map relative to the odometry: fn maps old map (x, y) to new.

        Apples are anchored to the continuous odometry frame, so the robot-to-apple geometry stays
        odometric while a GPS-driven estimate wanders (no ghost duplicate tracks, no misses).
        """
        self.tracker.transform(fn)
        self.bumps.transform(fn)

    def on_trunk_fix(self):
        """The localization has just been corrected on a trunk seen by the camera."""
        self.anchor.fixed = True

    def on_bump(self, now):
        """The bumper touches something (not the ground nor an apple)."""
        self.bumps.on_bump(now)

    def on_picked(self, apple_xy):
        """The gripper picked the apple that was at `apple_xy`: retire the matching track."""
        self.stats.picked += 1
        self.carried += 1
        hit = self.tracker.mark_picked_near(apple_xy, self.p.pick_gate)
        if self.state == PICK and hit in (None, self.target):
            if hit is None:
                self.tracker.mark_picked(self.target)
            self._enter_search(resume=True)

    def on_unloaded(self, count=None):
        if self.state != UNLOAD:
            return
        self.unload_requested = False
        self.stats.unloaded += self.carried if count is None else count
        self.carried = 0
        self.basket_full = False
        if self.resume_tree:
            self.resume_tree = False
            self._enter_goto_tree()
            return
        self.stats.loops_done += 1
        if self.p.loops and self.stats.loops_done >= self.p.loops:
            self._set_state(DONE)
            return
        self.tour.restart()
        self.views.grids = {}
        self._enter_goto_tree()

    # ---------------------------------------------------------------- helpers

    def _set_state(self, state, note=''):
        self.state = state
        self.stats.transitions.append((state, self.tree, note))

    # State of the parts, read-only except `k`.
    tree = property(attrgetter('tour.tree'))
    put_off = property(attrgetter('tour.put_off'))
    obstacles = property(attrgetter('bumps.obstacles'))
    order = property(attrgetter('views.order'))
    fill_ins = property(attrgetter('views.fill_ins'))
    k = property(attrgetter('views.k'), lambda self, value: setattr(self.views, 'k', value))

    def grid(self, tree):
        return self.views.grid(tree)

    def search_point(self, tree, index):
        return self.views.search_point(tree, index)

    def _closest_search_index(self, tree, xy):
        return self.views.closest_index(tree, xy)

    def _skip_covered(self):
        return self.views.skip_covered(self.tree)

    def _plan(self, goal, trunks, clearance):
        return plan_path(self._pose[:2], goal, trunks, clearance, bumps=self.obstacles,
                         bump_clearance=self.p.bump_clearance)

    def _enter_goto_tree(self, note=''):
        self._set_state(GOTO_TREE, note)
        entry = self.search_point(self.tree, self._closest_search_index(self.tree, self._pose[:2]))
        self.path = self._plan(entry, self.trees, self.p.travel_clearance)

    def _enter_goto_base(self, resume, note=''):
        self.resume_tree = resume
        self.target = self.target_since = self.reached_since = None
        self._set_state(GOTO_BASE, ('basket full' if resume else 'end of loop') + note)
        self.path = self._plan(self.depot, self.trees, self.p.travel_clearance)

    def _enter_search(self, resume=False, note=''):
        """Start the search pattern of the current tree, or resume it at the current point."""
        self.target = self.target_since = self.reached_since = None
        if not resume:
            self.views.start(self.tree, self._pose[:2])
        self._set_state(SEARCH, note)
        self._next_view()

    def _next_view(self):
        """Move to the current view, or the next one worth it; leave the tree if there is none."""
        if self._skip_covered():
            self._next_tree()
        else:
            self._start_move()

    def _start_move(self):
        goal = self.order[self.k][:2]
        self.path = self._plan(goal, [self.trees[self.tree]], self.p.circle_clearance)
        self.phase = 'move'
        self.look_until = None
        self.move_since = None

    def _next_tree(self):
        note = self.views.leave_note(self.tree)
        self.stats.trees_searched += 1
        self._advance_tree(note)

    def _advance_tree(self, note):
        self.goto_bumps = 0
        if self.tour.advance():
            self._enter_goto_tree(note)
        else:
            self._enter_goto_base(resume=False, note=f' ({note})')

    def approach_feasible(self, ax, ay):
        """True if the straight gripper approach to (ax, ay) keeps the base off the trunk."""
        xy = self._pose[:2]
        stop = approach_stop(xy, (ax, ay), self.approach.offset)
        return stop is not None and approach_is_clear(
            xy, stop, self.trees[self.tree], self.obstacles, self.p)

    def candidates(self):
        """Confirmed apples of the current tree that can be approached from here, nearest first."""
        x, y = self._pose[:2]
        cands = [t for t in self.views.pending(self.tree) if t.views >= self.tracker.min_views
                 and self.approach_feasible(t.x, t.y)]
        return sorted(cands, key=lambda t: math.hypot(t.x - x, t.y - y))

    # ---------------------------------------------------------------- tick

    def step(self, pose, now):
        """Advance the state machine; return the (linear, angular) velocity command."""
        cmd = self._tick(pose, now)
        self.last_v = cmd[0]
        return cmd

    def _tick(self, pose, now):
        self._pose = tuple(pose)
        if self.p.coverage and self.state in (SEARCH, PICK):
            self.grid(self.tree).mark(self._pose)
        if self.state is None:
            self._enter_goto_tree()
        if self.basket_full and self.state in (GOTO_TREE, ANCHOR, SEARCH, PICK):
            self._enter_goto_base(resume=True)
        escape = self._step_escape(now)
        if escape is not None:
            return escape
        handler = {
            GOTO_TREE: self._step_goto_tree,
            ANCHOR: self._step_anchor,
            SEARCH: self._step_search,
            PICK: self._step_pick,
            GOTO_BASE: self._step_goto_base,
            UNLOAD: lambda now: (0.0, 0.0),
            DONE: lambda now: (0.0, 0.0),
        }[self.state]
        return handler(now)

    def _step_escape(self, now):
        """Velocity command while driving away from a bump, None when not escaping."""
        if not self.bumps.active:
            if self.state in (UNLOAD, DONE) or not self.bumps.touching(now):
                return None
            self.stats.bumps += 1
            self.stats.obstacles += self.bumps.start(self._pose, self.last_v, now)
        cmd = self.bumps.step(now)
        if cmd is None:
            self._after_escape()
            return 0.0, 0.0
        return cmd

    def _after_escape(self):
        """Go on around what the robot hit, or give up what led it there if that is not possible."""
        where = self.bumps.where()
        if self.state == PICK:
            track = self.tracker.get(self.target)
            if track is not None and self.bumps.retry(track.id):
                # Stays a candidate if another approach avoids the contact point.
                self._enter_search(resume=True, note=f'bump{where}: apple kept')
                return
            if track is not None and track.state == 'active':
                self.tracker.mark_failed(track.id)
                self.stats.failed += 1
            self._enter_search(resume=True, note=f'bump{where}: gave up the apple')
        elif self.state == SEARCH:
            view = self.views.current
            if (view is not None and not self.bumps.blocked(view)
                    and self.bumps.retry((self.tree, self.k))):
                self._set_state(SEARCH, f'bump{where}: going around')
                self._start_move()
            else:
                self._skip_view(f'bump{where}: skipped a view')
        elif self.state == ANCHOR:
            self._enter_search(note=f'bump{where}')
        elif self.state == GOTO_TREE:
            self.goto_bumps += 1
            if self.goto_bumps < self.p.max_goto_bumps:
                self._enter_goto_tree(f'bump{where}')
            elif self.tour.try_later():
                self._advance_tree(f'tree {self.tree} put off')
            else:
                self.stats.trees_skipped += 1
                self._advance_tree(f'tree {self.tree} out of reach')
        elif self.state == GOTO_BASE:
            self._enter_goto_base(self.resume_tree, f' (bump{where})')

    def _skip_view(self, note):
        self.k += 1
        self._set_state(SEARCH, note)
        self._next_view()

    def _step_goto_tree(self, now):
        v, w, arrived = follow_path(self._pose, self.path, self.nav)
        if not arrived:
            return v, w
        self.goto_bumps = 0
        if self.p.anchor:
            self.anchor.start()
            self._set_state(ANCHOR)
        else:
            self._enter_search()
        return 0.0, 0.0

    def _step_anchor(self, now):
        cmd = self.anchor.step(self._pose, self.trees[self.tree])
        if cmd is None:
            self._enter_search(note='trunk fix' if self.anchor.fixed else 'no trunk fix')
            return 0.0, 0.0
        return cmd

    def _step_search(self, now):
        cands = self.candidates()
        if cands:
            self.target, self.target_since = cands[0].id, now
            self._set_state(PICK, f'track {cands[0].id}')
            return self._step_pick(now)
        if self.phase == 'move':
            if self.move_since is None:
                self.move_since = now
            elif now - self.move_since > self.p.view_timeout:
                self._skip_view('view not reached in time')
                return 0.0, 0.0
            v, w, arrived = follow_path(self._pose, self.path, self.nav)
            if not arrived:
                return v, w
            self.phase = 'face'
        if self.phase == 'face':
            w = face_rate(self._pose[2], self.order[self.k][2], self.p)
            if w is not None:
                return 0.0, w
            self.phase, self.look_until = 'look', now + self.p.look_time
        if now < self.look_until:
            return 0.0, 0.0
        self.k += 1
        self._next_view()
        return 0.0, 0.0

    def _step_pick(self, now):
        track = self.tracker.get(self.target)
        timed_out = now - self.target_since > self.p.approach_timeout or (
            self.reached_since is not None and now - self.reached_since > self.p.pick_timeout)
        if track is None or track.state != 'active' or timed_out:
            note = ''
            if track is not None and track.state == 'active':
                self.tracker.mark_failed(track.id)
                self.stats.failed += 1
                note = f'gave up track {track.id} at ({track.x:.2f}, {track.y:.2f})'
            self._enter_search(resume=True, note=note)
            return 0.0, 0.0
        v, w, reached = approach_command(*self._pose, track.x, track.y, self.approach)
        if reached and self.reached_since is None:
            self.reached_since = now
        return v, w

    def _step_goto_base(self, now):
        v, w, arrived = follow_path(self._pose, self.path, self.nav)
        if not arrived:
            return v, w
        self.goto_bumps = 0
        self._set_state(UNLOAD)
        self.unload_requested = True
        return 0.0, 0.0
