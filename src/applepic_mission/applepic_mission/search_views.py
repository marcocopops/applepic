"""Pure-Python choice of the camera views around a tree (no rclpy).

The views of a tree are first `search_points` points on a circle of radius `search_radius` around
the trunk, facing it, starting with the one closest to the robot. A CoverageGrid per tree records
the ground the camera has seen: views that would add less than `min_gain` are skipped, up to
`max_fill_in` best-gain views are added once the circle is done, and the tree is finished once
`coverage_goal` of its ground has been seen, unless a known apple is still waiting for a feasible
approach. An apple seen only once gets one more view aimed at it before leaving. Views too close to
a known obstacle are dropped.
"""
import math
from dataclasses import dataclass

from applepic_mission.coverage import CoverageGrid, camera_footprint
from applepic_navigation.controller import wrap_angle


@dataclass
class SearchParams:
    search_radius: float = 1.9      # m, circle of search points around the trunk
    search_points: int = 8
    apple_radius: float = 1.9       # m, apples farther from the trunk belong to no tree here
    circle_clearance: float = 1.7   # m, distance kept from the trunk between search points
    coverage: bool = True           # skip search points / leave trees using camera coverage
    coverage_goal: float = 0.995    # fraction of the tree ground to see before leaving it
    min_gain: float = 0.01          # skip a search point whose view adds less than this
    max_fill_in: int = 4            # extra best-gain views near the circle once it is done
    fill_in_gain: float = 0.005     # minimum coverage added by a fill-in view
    fill_in_angles: int = 24        # candidate angular positions of a fill-in view
    fill_in_offset: float = 0.6     # rad, candidate headings: trunk, +/- half and +/- this
    fill_in_radial: float = 0.2     # m, candidate fill-in views also this much inside/outside the
                                    # circle (sees the trunk foot / the outer ring edge)
    relook_ahead: float = 1.0       # m, an apple to look at again is placed this far ahead (mid view)
    coverage_looks: int = 1         # directions each place must be seen from: 2 finds more half-green apples, and takes longer (D46)
    coverage_r_min: float = 0.4     # m, covered annulus around the trunk (apple ring + margin)
    coverage_r_max: float = 1.7     # m


class SearchViews:
    """Views to visit around the current tree. `params` has the fields of SearchParams; `blocked`
    tells if the base cannot stand at a point (x, y, ...)."""

    def __init__(self, params, trees, tracker, blocked, camera=None):
        self.p = params
        self.trees = trees
        self.tracker = tracker
        self.blocked = blocked
        self.footprint = camera_footprint(camera)
        self.grids = {}             # tree index -> CoverageGrid of the current loop
        self.order = []             # views (x, y, yaw) to visit, in order
        self.k = 0                  # position in `order`
        self.fill_ins = 0
        self.relooked = set()       # ids of the once-seen tracks already given an extra view

    @property
    def current(self):
        """View to visit now, None once they are all done."""
        return self.order[self.k] if self.k < len(self.order) else None

    def start(self, tree, xy):
        """List the views of the search circle of `tree`, from the one closest to xy."""
        first = self.closest_index(tree, xy)
        n = self.p.search_points
        self.order = [self.view_pose(tree, 2.0 * math.pi * ((first + i) % n) / n)
                      for i in range(n)]
        self.k = 0
        self.fill_ins = 0

    def grid(self, tree):
        if tree not in self.grids:
            self.grids[tree] = CoverageGrid(
                self.trees[tree], self.p.coverage_r_min, self.p.coverage_r_max,
                footprint=self.footprint, looks=self.p.coverage_looks)
        return self.grids[tree]

    def search_point(self, tree, index):
        tx, ty = self.trees[tree]
        a = 2.0 * math.pi * index / self.p.search_points
        return tx + self.p.search_radius * math.cos(a), ty + self.p.search_radius * math.sin(a)

    def closest_index(self, tree, xy):
        """Search point of `tree` closest to xy, among those not blocked if there are any."""
        indices = range(self.p.search_points)
        free = [i for i in indices if not self.blocked(self.search_point(tree, i))]
        return min(free or indices, key=lambda i: math.dist(self.search_point(tree, i), xy))

    def view_pose(self, tree, angle, offset=0.0, radius=None):
        """Point of the search circle of `tree` at `angle`, facing the trunk (+ `offset` rad)."""
        tx, ty = self.trees[tree]
        r = self.p.search_radius if radius is None else radius
        return (tx + r * math.cos(angle), ty + r * math.sin(angle),
                wrap_angle(angle + math.pi + offset))

    def pending(self, tree):
        """Active apples of `tree`, confirmed (not approachable from here) or seen once."""
        trunk = self.trees[tree]
        return [t for t in self.tracker.tracks if t.state == 'active'
                and math.dist((t.x, t.y), trunk) <= self.p.apple_radius]

    def skip_covered(self, tree):
        """Advance past views adding no coverage, append fill-in views once the circle is done;
        return True when the tree is finished."""
        while self.k < len(self.order) and self.blocked(self.order[self.k]):
            self.k += 1
        if self.k >= len(self.order):
            view = self._relook_view(tree)
            if view is not None:
                self.order.append(view)
                return False
        if not self.p.coverage or self.pending(tree):
            return self.k >= len(self.order)
        grid = self.grid(tree)
        if grid.fraction >= self.p.coverage_goal:
            return True
        while self.k < len(self.order) and grid.gain(self.order[self.k]) < self.p.min_gain:
            self.k += 1
        if self.k >= len(self.order) and self.fill_ins < self.p.max_fill_in:
            view = self._fill_in_view(tree)
            if view is not None:
                self.order.append(view)
                self.fill_ins += 1
        return self.k >= len(self.order)

    def leave_note(self, tree):
        """Why `tree` is left: its coverage and the active tracks it still has."""
        note = f'left tree {tree}'
        if self.p.coverage:
            note += f', coverage {self.grid(tree).fraction:.2f}'
        pending = [f'{t.id}x{t.views}@({t.x:.2f}, {t.y:.2f})' for t in self.pending(tree)]
        return note + (f', pending {" ".join(pending)}' if pending else '')

    def _candidate_views(self, tree):
        """fill_in_angles positions x 3 radii x 5 headings near the search circle."""
        r, dr, off = self.p.search_radius, self.p.fill_in_radial, self.p.fill_in_offset
        # Keep the views off the trunk-avoidance circle used to move between them.
        radii = {max(r - dr, self.p.circle_clearance + 0.05), r, r + dr}
        for i in range(self.p.fill_in_angles):
            a = 2.0 * math.pi * i / self.p.fill_in_angles
            for radius in sorted(radii):
                if self.blocked(self.view_pose(tree, a, 0.0, radius)):
                    continue
                for o in (0.0, -off / 2, off / 2, -off, off):
                    yield self.view_pose(tree, a, o, radius)

    def _fill_in_view(self, tree):
        """View near the search circle adding the most coverage of `tree`, None if too little."""
        grid = self.grid(tree)
        best, best_gain = None, self.p.fill_in_gain
        for view in self._candidate_views(tree):
            g = grid.gain(view)
            if g > best_gain:
                best, best_gain = view, g
        return best

    def _relook_view(self, tree):
        """View with an apple of `tree` seen only once in the middle of the image, or None."""
        once = [t for t in self.pending(tree)
                if t.views < self.tracker.min_views and t.id not in self.relooked]
        if not once:
            return None
        self.relooked.add(once[0].id)
        target = (once[0].x, once[0].y)

        def miss(view):
            mid = (view[0] + self.p.relook_ahead * math.cos(view[2]),
                   view[1] + self.p.relook_ahead * math.sin(view[2]))
            return math.dist(mid, target)
        return min(self._candidate_views(tree), key=miss, default=None)
