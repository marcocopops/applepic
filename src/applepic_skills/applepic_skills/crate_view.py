"""Places and sizes of the apples in the crate, from a few pictures of the wrist camera (no ROS here).

The apples touch: their red outlines join, and there is no outline per apple to fit. So it works the other way round: which spheres, inside the known crate, explain
all the pictures together? Each sphere is drawn in each picture, hidden by the boards, by the finger and by the spheres in front of it, and scored:
red must be inside, wood and foam outside, and its outline must follow edges of the picture. Spheres are added one by one, then all are moved until the score no longer grows.
Everything is computed in the crate frame (link `basket_link`): x forward along the floor, y left, z normal to the floor.
"""
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import cv2
import numpy as np

SCALE = 2                       # the pictures are used at half their size
SMALLEST, LARGEST = 0.028, 0.047        # m, radius of an apple
SKIN = 0.0016                   # m, added to the radius found: the blurred outline and the flat shape make it too small (pictures of the tuning set)
USUAL = 0.038                   # m
SQUASHED = 0.94                 # height of the centre of an apple lying on the floor / its radius: apples are flatter than spheres
HOLE = 150                      # px at half size
AROUND = np.linspace(0, 2 * np.pi, 48, endpoint=False)
RING = np.stack([np.cos(AROUND), np.sin(AROUND)], 1)


@dataclass
class Params:
    edge: float = 0.6           # weight of an outline that follows edges everywhere, against the area of the apple
    wood: float = 1.0           # weight of a pixel of the crate inside an apple, against a red one
    usual_edge: float = 0.25    # an outline that follows edges less than this costs
    apart: float = 0.6          # cost of apples that enter one another, or the boards, by 1 cm
    lying: float = 0.25         # cost of an apple that does not lie on the floor
    least: float = 0.25         # gain that an apple must bring to be added


class Crate:
    """Boards of the link `basket_link` of the URDF, as boxes, and where it is in the robot frame."""

    def __init__(self, urdf, link='basket_link', base='base_footprint'):
        root = ET.fromstring(urdf)
        parents = {j.find('child').get('link'): j for j in root.findall('joint') if j.find('child') is not None}
        self.pose = np.eye(4)
        tip = link
        while tip != base:
            joint = parents[tip]
            self.pose = _pose(joint.find('origin')) @ self.pose
            tip = joint.find('parent').get('link')
        self.boxes = []
        for visual in next(e for e in root.findall('link') if e.get('name') == link).findall('visual'):
            box = visual.find('geometry/box')
            if box is not None:
                self.boxes.append((_pose(visual.find('origin')), np.array([float(v) for v in box.get('size').split()]) / 2))
        flat = [(p, h) for p, h in self.boxes if h[2] < 0.01 and h[0] > 0.02 and h[1] > 0.02]
        self.floor = max(p[2, 3] + h[2] for p, h in flat)
        self.walls = [(p, h) for p, h in self.boxes if not any(p is q for q, _ in flat)]
        corners = np.concatenate([(p[:3, :3] @ (h[:, None] * np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1)) + p[:3, 3:]).T for p, h in self.boxes])
        self.low, self.high = corners.min(0), corners.max(0)
        self._turns = np.stack([p[:3, :3] for p, _ in self.walls])
        self._middles, self._halves = np.stack([p[:3, 3] for p, _ in self.walls]), np.stack([h for _, h in self.walls])
        self._floors = flat

    def distance(self, places):
        """From points (n, 3) to the nearest wall."""
        local = np.einsum('kji,nkj->nki', self._turns, places[:, None] - self._middles)
        return np.linalg.norm(np.maximum(np.abs(local) - self._halves, 0), axis=-1)

    def above_floor(self, x, y):
        return np.any([(np.abs(x - p[0, 3]) < h[0]) & (np.abs(y - p[1, 3]) < h[1]) for p, h in self._floors], axis=0)

    def seams(self, step=0.006):
        """Points every `step` along the edges of all boards, and the directions of these edges."""
        points, ways = [], []
        for p, h in self.boxes:
            for axis in range(3):
                b, c = (axis + 1) % 3, (axis + 2) % 3
                if 2 * h[axis] < 0.03:
                    continue
                along = np.arange(-h[axis] + 0.004, h[axis], step)
                for sb in (1, -1):
                    for sc in (1, -1):
                        line = np.zeros((len(along), 3))
                        line[:, axis], line[:, b], line[:, c] = along, sb * h[b], sc * h[c]
                        points.append(line @ p[:3, :3].T + p[:3, 3])
                        ways.append(np.tile(p[:3, axis], (len(along), 1)))
        return np.concatenate(points), np.concatenate(ways)

    def depth(self, origin, rays):
        """Distance along unit rays (..., 3) to the first board, infinite without any."""
        best = np.full(rays.shape[:-1], np.inf)
        for p, h in self.boxes:
            start, way = (origin - p[:3, 3]) @ p[:3, :3], rays @ p[:3, :3]
            way = np.where(np.abs(way) < 1e-9, 1e-9, way)
            a, b = (-h - start) / way, (h - start) / way
            enter, leave = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
            best = np.where((enter < leave) & (enter > 0), np.minimum(best, enter), best)
        return best


def _pose(origin):
    out = np.eye(4)
    if origin is not None:
        (r, p, y), out[:3, 3] = ([float(v) for v in origin.get(key, '0 0 0').split()] for key in ('rpy', 'xyz'))
        (cr, cp, cy), (sr, sp, sy) = np.cos((r, p, y)), np.sin((r, p, y))
        out[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                       [-sp, cp * sr, cp * cr]]
    return out


def evidence(bgr):
    """+1 where the picture shows an apple, -1 where it shows the crate, 0 where the colour does not tell.

    The wood is orange brown, a hue between the red and the yellow stripes of the apples, but duller than a stripe in the same light. These limits belong to this wood:
    another crate needs others.
    """
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2HSV)
    h, s, v = (hsv[..., k].astype(int) for k in range(3))
    sure = (((h <= 7) | (h >= 165)) & (s > 100) | (h >= 20) & (h <= 34) & (s > 60)) & (v > 35)
    middle = (h > 7) & (h < 20) & (s > 50)
    vivid = s * v / 255
    stripe = middle & ((v > 225) | (vivid > 125) | (h < 12) & (v > 155) & (vivid > 95))
    sure |= stripe
    sure = cv2.morphologyEx(sure.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    apple = cv2.morphologyEx(sure, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    # Highlights, stalks, bruises: small holes
    lines, tree = cv2.findContours(apple, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    for k, line in enumerate(lines):
        if tree[0][k][3] >= 0 and cv2.contourArea(line) < HOLE:
            cv2.drawContours(apple, lines, k, 1, -1)
    foam = (h > 95) & (h < 135) & (s < 190)
    return np.where(apple > 0, 1.0, np.where(middle & ~stripe | foam, -1.0, np.where(v < 30, -0.5, 0.0))).astype(np.float32)


def edges(bgr):
    """Unit gradient times its strength (0 to 1), of the channel that changes most."""
    lab = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB), (0, 0), 1.2).astype(np.float32)
    gx, gy = cv2.Sobel(lab, cv2.CV_32F, 1, 0) / 8, cv2.Sobel(lab, cv2.CV_32F, 0, 1) / 8
    best = (gx**2 + gy**2).argmax(-1)[..., None]
    gx, gy = np.take_along_axis(gx, best, -1)[..., 0], np.take_along_axis(gy, best, -1)[..., 0]
    size = np.hypot(gx, gy)
    strength = size / (size + 4.0)
    return np.stack([gx, gy], -1) / np.maximum(size, 1e-6)[..., None] * strength[..., None]


class View:
    """One picture, in the crate frame. `camera`: optical frame in the robot frame (4, 4). `k`: fx, fy, cx, cy. `hidden`: pixels to ignore (the finger)."""

    def __init__(self, crate, bgr, camera, k, hidden=None):
        size = bgr.shape[1] // SCALE, bgr.shape[0] // SCALE
        self.bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        self.k = np.array(k, float) / SCALE
        self.size, self.crate = size, crate
        self.known = np.ones(size[::-1], bool) if hidden is None else cv2.resize(hidden.astype(np.uint8), size, interpolation=cv2.INTER_NEAREST) == 0
        self.evidence = evidence(self.bgr) * self.known
        self.edges = edges(self.bgr)
        self.move(camera)

    def move(self, camera):
        pose = np.linalg.inv(self.crate.pose) @ camera
        self.origin, self.turn = pose[:3, 3], pose[:3, :3]
        fx, fy, cx, cy = self.k
        u, v = np.meshgrid(np.arange(self.size[0]) + 0.5, np.arange(self.size[1]) + 0.5)
        rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1)
        rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
        self.boards = self.crate.depth(self.origin, rays @ self.turn.T)

    def outline(self, spheres):
        """Pixels (n, 48, 2) of the outlines of spheres (n, 4), normals (n, 48, 2) in the picture, distance (n,) to the outline, usable (n,)."""
        local = (spheres[:, :3] - self.origin) @ self.turn
        distance = np.linalg.norm(local, axis=1)
        axis = local / distance[:, None]
        half = np.arcsin(np.clip(spheres[:, 3] / distance, 0, 0.95))
        side = np.cross(axis, [0.0, 1.0, 0.0])
        side /= np.linalg.norm(side, axis=1)[:, None]
        up = np.cross(axis, side)
        way = np.cos(half)[:, None, None] * axis[:, None] + np.sin(half)[:, None, None] * (RING[None, :, :1] * side[:, None] + RING[None, :, 1:] * up[:, None])
        good = (way[..., 2] > 0.15).all(1)
        depth = np.maximum(way[..., 2], 0.15)
        fx, fy, cx, cy = self.k
        points = np.stack([cx + fx * way[..., 0] / depth, cy + fy * way[..., 1] / depth], -1)
        along = np.roll(points, -1, 1) - np.roll(points, 1, 1)
        normal = np.stack([-along[..., 1], along[..., 0]], -1)
        normal /= np.maximum(np.linalg.norm(normal, axis=-1, keepdims=True), 1e-9)
        return points, normal, distance * np.cos(half), good

    def look(self, image, points):
        """Values of `image` at pixels, and which pixels are in the picture."""
        u, v = np.floor(points[..., 0]).astype(int), np.floor(points[..., 1]).astype(int)
        inside = (u >= 1) & (v >= 1) & (u < self.size[0] - 1) & (v < self.size[1] - 1)
        return image[np.clip(v, 0, self.size[1] - 1), np.clip(u, 0, self.size[0] - 1)], inside


class Scene:
    """All the pictures together. A sphere is (x, y, z, radius) in the crate frame."""

    def __init__(self, crate, views, params=Params()):
        self.crate, self.views, self.p = crate, views, params

    # One sphere alone, many at once: where to start
    def candidates(self, step=0.008, radii=(0.031, 0.035, 0.039, 0.043)):
        c, all_spheres = self.crate, []
        for r in radii:
            x, y = (g.ravel() for g in np.meshgrid(np.arange(c.low[0], c.high[0], step), np.arange(c.low[1], c.high[1], step)))
            places = np.stack([x, y, np.full(x.size, c.floor + SQUASHED * r)], 1)
            places = places[c.above_floor(x, y)]
            places = places[(c.distance(places) > r - 0.006).all(1)]
            all_spheres.append(np.column_stack([places, np.full(len(places), r)]))
        spheres = np.concatenate(all_spheres)
        total, weight, edge, edge_weight = np.zeros((4, len(spheres)))
        for view in self.views:
            points, normal, depth, good = view.outline(spheres)
            middle = points.mean(1)
            boards, inside = view.look(view.boards, points)
            free = inside & (boards > depth[:, None] - 0.006) & good[:, None]
            known, _ = view.look(view.known, points)
            free &= known
            g, _ = view.look(view.edges, points)
            edge += (np.abs((g * normal).sum(-1)) * free).sum(1)
            edge_weight += free.sum(1)
            samples = middle[:, None] + np.concatenate([(points[:, ::3] - middle[:, None]) * f for f in (0.92, 0.75, 0.5, 0.2)], 1)
            e, inside = view.look(view.evidence, samples)
            boards, _ = view.look(view.boards, samples)
            seen = inside & (boards > depth[:, None] - 0.006) & good[:, None]
            total += (e * seen).sum(1)
            weight += (seen & (e != 0)).sum(1)
        score = total / np.maximum(weight, 20) + self.p.edge * edge / np.maximum(edge_weight, 20)
        score[weight < 20] = -1
        return spheres, score

    def draw(self, spheres):
        """Per view and sphere: box of the picture, its pixels there that no board hides, distance; None if it is out of the picture."""
        out = []
        for view in self.views:
            points, normal, depth, good = view.outline(spheres)
            row = []
            for k in range(len(spheres)):
                low, high = np.floor(points[k].min(0)).astype(int), np.ceil(points[k].max(0)).astype(int) + 1
                low, high = np.maximum(low, 0), np.minimum(high, view.size)
                if not good[k] or (high - low < 2).any():
                    row.append(None)
                    continue
                pixels = np.zeros((high[1] - low[1], high[0] - low[0]), np.uint8)
                cv2.fillPoly(pixels, [np.round((points[k] - low - 0.5) * 16).astype(np.int32)], 1, shift=4)
                pixels = (pixels > 0) & (view.boards[low[1]:high[1], low[0]:high[0]] > depth[k] - 0.006)
                row.append((slice(low[1], high[1]), slice(low[0], high[0]), pixels, depth[k], points[k], normal[k]))
            out.append(row)
        return out

    def _overlap(self, sphere, others):
        """How much a sphere enters its neighbours and the walls, cm^2."""
        cost = np.maximum(sphere[3] - 0.003 - self.crate.distance(sphere[None, :3])[0], 0)
        cost = (cost**2).sum()
        if len(others):
            gap = np.linalg.norm(others[:, :3] - sphere[:3], axis=1) - 0.94 * (others[:, 3] + sphere[3])
            cost += (np.minimum(gap, 0)**2).sum()
        if not self.crate.above_floor(sphere[0], sphere[1]):
            cost += 0.02**2
        lift = sphere[2] - self.crate.floor - SQUASHED * sphere[3]
        return 1e4 * cost, lift

    def gain(self, sphere, drawn, others, others_drawn, covered):
        """What this sphere brings to the score, the others staying where they are."""
        total = 0.0
        for view, one, rest, cover in zip(self.views, drawn, others_drawn, covered):
            if one is None:
                continue
            rows, cols, pixels, depth, points, normal = one
            e = view.evidence[rows, cols]
            new = pixels & ~cover[rows, cols]
            values = e[new]
            size = np.pi * (USUAL * view.k[0] / depth)**2            # not its own area: a small sphere in a large apple would lose nothing
            area = np.where(values > 0, values, self.p.wood * values).sum() / size
            # Outline: only where nothing is in front of it
            total += area + self._outline(view, one, rest)
        return total - self._cost(sphere, others)

    def _outline(self, view, one, rest):
        _, _, _, depth, points, normal = one
        g, inside = view.look(view.edges, points)
        boards, _ = view.look(view.boards, points)
        known, _ = view.look(view.known, points)
        free = inside & known & (boards > depth - 0.006)
        for other in rest:
            if other is not None and other[3] < depth:
                u, v = np.floor(points[:, 0]).astype(int) - other[1].start, np.floor(points[:, 1]).astype(int) - other[0].start
                there = (u >= 0) & (v >= 0) & (u < other[2].shape[1]) & (v < other[2].shape[0])
                there[there] = other[2][v[there], u[there]]
                free &= ~there
        follow = np.abs((g * normal).sum(-1))
        return self.p.edge * (follow[free].sum() - self.p.usual_edge * free.sum()) / len(points)

    def _cost(self, sphere, others):
        overlap, lift = self._overlap(sphere, others)
        lift /= 0.01
        return self.p.apart * overlap + self.p.lying * (min(lift, 1.0 + 0.2 * lift) if lift > 0 else -3 * lift)

    def total(self, spheres, drawn):
        """Score of all the spheres together: each pixel counts for the nearest one. `least` is what each sphere must be worth."""
        out = -self.p.least * len(spheres)
        for view, row in zip(self.views, drawn):
            cover = np.zeros(view.size[::-1], bool)
            for k in sorted((k for k, d in enumerate(row) if d is not None), key=lambda k: row[k][3]):
                rows, cols, pixels, depth = row[k][:4]
                values = view.evidence[rows, cols][pixels & ~cover[rows, cols]]
                cover[rows, cols] |= pixels
                out += np.where(values > 0, values, self.p.wood * values).sum() / (np.pi * (USUAL * view.k[0] / depth)**2)
                out += self._outline(view, row[k], row)
        return out - sum(self._cost(s, spheres[k + 1:]) for k, s in enumerate(spheres))

    def _context(self, drawn, skip):
        rest = [[d for k, d in enumerate(row) if k != skip] for row in drawn]
        covered = []
        for view, row in zip(self.views, rest):
            cover = np.zeros(view.size[::-1], bool)
            for d in row:
                if d is not None:
                    cover[d[0], d[1]] |= d[2]
            covered.append(cover)
        return rest, covered

    def improve(self, spheres, drawn, k, steps):
        """Move sphere k while it helps. Returns its gain."""
        others = np.delete(spheres, k, 0)
        rest, covered = self._context(drawn, k)
        best = self.gain(spheres[k], [row[k] for row in drawn], others, rest, covered)
        for step in steps:
            moves = step * MOVES
            for _ in range(6):
                tries = spheres[k] + moves
                tries[:, 3] = np.clip(tries[:, 3], SMALLEST, LARGEST)
                shots = self.draw(tries)
                gains = [self.gain(t, [row[j] for row in shots], others, rest, covered) for j, t in enumerate(tries)]
                j = int(np.argmax(gains))
                if gains[j] <= best + 1e-4:
                    break
                best, spheres[k] = gains[j], tries[j]
                for row, shot in zip(drawn, shots):
                    row[k] = shot[j]
        return best

    def add(self, found, drawn, most, steps=(0.004, 0.002)):
        """Add spheres while they help."""
        spheres, tried = self.starts, np.zeros((0, 3))
        while len(found) < most:
            rest, covered = self._context(drawn, -1)
            room = np.ones(len(spheres), bool)
            for f in found:
                room &= np.linalg.norm(spheres[:, :3] - f[:3], axis=1) > 0.7 * (spheres[:, 3] + f[3])
            for t in tried:
                room &= np.linalg.norm(spheres[:, :3] - t, axis=1) > 0.012
            pick = _spread(spheres, np.flatnonzero(room), 24)
            if not len(pick):
                break
            shots = self.draw(spheres[pick])
            gains = np.array([self.gain(spheres[i], [row[j] for row in shots], found, rest, covered) for j, i in enumerate(pick)])
            j = int(gains.argmax())
            new = np.vstack([found, spheres[pick[j]]])
            again = [[*row, shot[j]] for row, shot in zip(drawn, shots)]
            if self.improve(new, again, len(new) - 1, steps) >= self.p.least:
                found, drawn = new, again
                continue
            tried = np.vstack([tried, spheres[pick[j], :3], new[-1, :3]])
            if gains[j] < self.p.least - 0.5 or len(tried) > 12:
                break
        return found, drawn

    def settle(self, found, drawn, *all_steps):
        for steps in all_steps:
            for k in range(len(found)):
                self.improve(found, drawn, k, steps)
        return found, drawn

    def solve(self, most=12):
        """The best of two searches: small apples in a corner are easily taken for one large, unless small ones are tried first."""
        spheres, score = self.candidates()
        order = np.argsort(-score)
        good = spheres[order[score[order] > 0.3]]
        small = good[:, 3] < 0.034
        results = [self._solve(starts, most) for starts in (good, np.concatenate([good[small], good[~small]]))]
        return max(results, key=lambda r: r[2])[:2]

    def _solve(self, starts, most):
        self.starts = starts
        found, drawn = self.add(np.zeros((0, 4)), [[] for _ in self.views], most)
        found, drawn = self.settle(found, drawn, (0.006, 0.003), (0.003, 0.0015))
        # One large sphere may stand for two small apples, or stop its neighbours from being found: take each one out, and look again
        best = self.total(found, drawn)
        for _ in range(3):
            before = best
            for k in range(len(found)):
                if k >= len(found):
                    break
                fewer, less = np.delete(found, k, 0), [[d for j, d in enumerate(row) if j != k] for row in drawn]
                rest = self.total(fewer, less)
                for start in self._instead(found[k]):
                    new, again = self._with(fewer, less, start)
                    for j in range(len(fewer), len(new)):
                        self.improve(new, again, j, (0.004, 0.002))
                    value = self.total(new, again)
                    if value > best + 0.02:
                        new, again = self.settle(new, again, (0.003, 0.0015))
                        found, drawn, best = new, again, self.total(new, again)
                        break
                else:
                    if rest > best:
                        found, drawn, best = fewer, less, rest
            found, drawn = self.add(found, drawn, most)
            best = self.total(found, drawn)
            if best < before + 0.02:
                break
        found, drawn = self.settle(found, drawn, (0.003, 0.0015), (0.0015, 0.0008))
        gains = []
        for k in range(len(found)):
            rest, covered = self._context(drawn, k)
            gains.append(self.gain(found[k], [row[k] for row in drawn], np.delete(found, k, 0), rest, covered))
        good = np.array(gains, float) >= self.p.least
        return found[good], np.array(gains, float)[good], self.total(found, drawn)

    def _with(self, fewer, less, extra):
        shots = self.draw(extra)
        return np.vstack([fewer, extra]), [[*row, *shot] for row, shot in zip(less, shots)]

    def _instead(self, sphere):
        """What could be there instead of this sphere: two small ones, in four directions."""
        if sphere[3] < 0.033:
            return
        r = 0.031
        for angle in np.arange(4) * np.pi / 4:
            aside = r * np.array([np.cos(angle), np.sin(angle)])
            yield np.array([[*(sphere[:2] + s * aside), self.crate.floor + SQUASHED * r, r] for s in (1, -1)])


def _directions():
    moves = [np.eye(4)[k] * s for k in range(4) for s in (1, -1)]
    moves += [np.array([a, b, 0, 0]) * 0.7 for a in (1, -1) for b in (1, -1)]
    moves += [np.array([0, 0, s * SQUASHED, s]) for s in (1, -1)]         # larger, still on the floor
    return np.array(moves)


MOVES = _directions()


def _spread(spheres, allowed, count):
    """The first `count` of `allowed` that are not near one another."""
    out = []
    for i in allowed:
        if all(np.linalg.norm(spheres[i, :3] - spheres[j, :3]) > 0.02 for j in out):
            out.append(i)
            if len(out) == count:
                break
    return out


def joint_errors(crate, pictures, joints, camera, k, hidden=None, most=0.02):
    """What to add to the joint angles of the encoders [rad] so that the boards of the crate are drawn on their edges in the pictures.

    `pictures`: BGR. `joints`: angles at each picture. `camera`: function, joint angles -> optical frame of the camera in the robot frame. The error of a joint is the
    same in all pictures: a servo mounted a little off.
    """
    crate_from_robot, seams = np.linalg.inv(crate.pose), crate.seams()
    looks = []
    for bgr, q in zip(pictures, joints):
        view = View(crate, bgr, camera(q), k, hidden)
        lab = cv2.cvtColor(view.bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        maps = []
        for blur in (3.0, 1.5):
            soft = cv2.GaussianBlur(lab, (0, 0), blur)
            gx, gy = (cv2.Sobel(soft, cv2.CV_32F, *d) / 8 for d in ((1, 0), (0, 1)))
            best = (gx**2 + gy**2).argmax(-1)[..., None]
            g = np.stack([np.take_along_axis(gx, best, -1)[..., 0], np.take_along_axis(gy, best, -1)[..., 0]], -1)
            size = np.linalg.norm(g, axis=-1, keepdims=True)
            maps.append(g / (size + 2.0))
        # Parts of the edges that are seen, with no apple nor finger near them
        points, way = seams
        pixels, distance = _project(points, view.origin, view.turn, view.k)
        clear = cv2.erode((view.known & (view.evidence <= 0)).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        there, inside = view.look(clear, pixels)
        boards, _ = view.look(cv2.dilate(np.where(np.isfinite(view.boards), view.boards, 0).astype(np.float32), np.ones((3, 3))), pixels)
        use = inside & there & (distance > 0) & (boards > distance - 0.004)
        looks.append((view, maps, points[use], way[use], np.array(q, float)))

    def score(error, level):
        out, count = 0.0, 1
        for view, maps, points, way, q in looks:
            if not len(points):
                continue
            pose = crate_from_robot @ camera(q + np.append(error, 0.0))
            a, _ = _project(points, pose[:3, 3], pose[:3, :3], view.k)
            b, _ = _project(points + 0.005 * way, pose[:3, 3], pose[:3, :3], view.k)
            line = b - a
            normal = np.stack([-line[:, 1], line[:, 0]], -1) / np.maximum(np.linalg.norm(line, axis=1), 1e-6)[:, None]
            g, inside = view.look(maps[level], a)
            out += (np.abs((g * normal).sum(-1)) * inside).sum()
            count += len(points)
        return out / count - 20.0 * (error**2).sum()

    error = np.zeros(5)
    around = np.stack(np.meshgrid(*[[-1, 0, 1]] * 5), -1).reshape(-1, 5)
    for step, level in ((0.008, 0), (0.004, 0), (0.003, 1), (0.0015, 1)):
        for _ in range(3):
            tries = np.clip(error + step * around, -most, most)
            values = [score(t, level) for t in tries]
            best = tries[int(np.argmax(values))]
            if np.allclose(best, error):
                break
            error = best
    return np.append(error, 0.0)


def _project(points, origin, turn, k):
    """Pixels and distances, negative behind the camera."""
    local = (points - origin) @ turn
    depth = np.maximum(local[:, 2], 0.02)
    return (np.stack([k[2] + k[0] * local[:, 0] / depth, k[3] + k[1] * local[:, 1] / depth], -1),
            np.where(local[:, 2] > 0.03, np.linalg.norm(local, axis=1), -1.0))


def find_apples(crate, pictures, k, hidden=None, params=Params()):
    """[(x, y, z, radius)] in the robot frame, with the gain of each one. `pictures`: [(BGR picture, optical frame of the camera in the robot frame)]."""
    scene = Scene(crate, [View(crate, bgr, camera, k, hidden) for bgr, camera in pictures], params)
    spheres, gains = scene.solve()
    out = spheres + [0, 0, 0, SKIN]
    out[:, :3] = spheres[:, :3] @ crate.pose[:3, :3].T + crate.pose[:3, 3]
    return out, gains
