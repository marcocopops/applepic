"""Emptying the crate with its own eyes: look, take one apple, put it down on the ground, look again (no ROS here).

`Unloader.step` is called at each joint state and answers with the joint targets. The work itself is written as generators that wait one step at each `yield`.
What takes long (finding the apples, planning) is asked to functions that answer with a future: the arm holds still meanwhile.
Movements and corrections are those of sim_newton/scripts/check_unload.py (D45, D47), with no true place anywhere.
"""
from collections import deque

import numpy as np

FREE, CARRY, DOWN = 1.6, 0.8, 0.5         # rad/s, fastest joint
BLOCKED, FOR = 0.15, 0.2                  # rad, s: a joint this far from its target for this long is blocked
LAG = np.array([0.102, 0.065, 0.077, 0.119, 0.084, 0.055])        # s, how late each servo follows its target
SQUEEZE = 0.035                           # rad, how far beyond the apple the jaw is sent: 2.4 N m of the 2.94 of the servo
CLOSED = np.radians(12)                   # jaw closed further than this: no apple of 6 cm in it
TRIM, TRIM_RATE = 0.06, 3.0               # rad, 1/s
AGAIN = 0.03                              # m, around the place of a failed try: another apple is tried first
MISSES, NO_WAY = 8, 3                     # failed tries in a row, looks in a row without any grasp, before the crate is given up
SETTLE = 0.4                              # s, stopped before a picture
ROW = 0.04                                # m, places whose x differs less than this are in the same row
FEW = 5                                   # apples: two pictures are enough for so few of them
ALL, MOST, SOME = (0, 1, 3, 2), (0, 1, 3), (0, 3)        # poses of crate_look.json: the third brings nothing more (tuning pictures, D49)
DEEP = ((0.006, 0.012), (0.0, 0.004))     # m, how much lower than usual the fingers go around an apple: deep first
LAST = 2                                  # places: with so few left, no way to take an apple means no way to put it there
FRONT = 0.17                              # m, x of the outside of the front wall
GRAVITY = 9.81


class Jam(Exception):
    """A joint is blocked: the encoders say so."""


class Slipped(Exception):
    """The apple left the gripper on the way."""


class Missed(Exception):
    """The jaw closed on nothing."""


class Weight:
    """Bending of the servos under the weight of the empty arm. `numbers`: what learning/scripts/unload_arm.py says when it starts."""

    def __init__(self, numbers):
        self.position, self.rotation, self.stiffness, self.mass, self.com = (
            np.array(numbers[k], float) for k in ('joint_position', 'joint_rotation', 'stiffness', 'mass', 'com'))

    def bending(self, q):
        """Offset [rad] of each joint target that holds the arm at `q`; none for the jaw."""
        place, turn, origins, axes, centres = np.zeros(3), np.eye(3), [], [], []
        for j in range(6):
            place, turn = place + turn @ self.position[j], turn @ self.rotation[j]
            origins.append(place)
            axes.append(turn[:, 2])
            c, s = np.cos(q[j]), np.sin(q[j])
            turn = turn @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            centres.append(place + turn @ self.com[j + 1])
        out = np.zeros(6)
        for j in range(5):
            moment = sum(self.mass[k + 1] * (centres[k] - origins[j]) for k in range(j, 6))
            out[j] = GRAVITY * (axes[j][0] * moment[1] - axes[j][1] * moment[0]) / self.stiffness[j]
        return out


class Unloader:

    def __init__(self, weight, folded, looks, plan, see, grip):
        """`plan(**request)`: future of the answer of the planner. `see(shots, correction)`: future of (apples (n, 4) as x y z radius, correction of the joints).

        `grip(q)`: middle of the gripper in the robot frame. `looks`: poses of crate_look.json.
        """
        self.weight, self.folded, self.looks = weight, np.array(folded, float), [np.array(q, float) for q in looks]
        self.plan, self.see, self.grip = plan, see, grip
        self.correction = np.zeros(6)       # true joint angle - angle read
        self.seed = 0
        self.script = None

    def start(self, spots, laid=(), in_crate=0, again=False):
        """`spots`: (x, y) free places on the ground. `laid`: (x, y) of the apples already there."""
        self.spots = [(float(x), float(y)) for x, y in spots]
        self.laid = [[float(x), float(y), 0.045, 0.09] for x, y in laid]
        self.in_crate, self.known_joints = in_crate, again
        self.used, self.dropped, self.left, self.message = [], 0, 0, ''
        self.now = self.lost_for = 0.0
        self.read = self.target = None
        self.trim, self.squeezing, self.holding = np.zeros(5), False, False
        self.history, self.wanted, self.picture = deque(maxlen=120), None, None
        self.phase, self.canceled, self.finished, self.log = 'look', False, False, []
        self.script = self._empty()

    # ------------------------------------------------------------ one step

    def step(self, now, read, holding):
        """Joint targets [rad] for the servos. `read`: joint angles of the encoders. `holding`: both fingers touch the same apple."""
        read = np.array(read, float)
        dt = float(np.clip(now - self.now, 0.0, 0.05)) if self.read is not None else 0.0
        self.now, self.read, self.holding = now, read, holding
        if self.target is None:
            self.target = self.last = self.expected = self.joints
        self.history.append((now, read))
        self.expected = self.expected + (self.target - self.expected) * (1 - np.exp(-dt / LAG))
        self.lost_for = 0.0 if holding else self.lost_for + dt
        if not self.finished:
            try:
                next(self.script)
            except StopIteration:
                self.finished = True
        # Friction stops the servos up to 0.03 rad too early, fingers 7 mm too high: corrected slowly from the encoders
        self.trim = np.clip(self.trim - TRIM_RATE * dt * self.behind[:5], -TRIM, TRIM)
        order = self.target - self.correction + self.weight.bending(self.target)
        if self.squeezing:                  # constant torque, whatever the jaw meets
            order[5] = max(read[5] - SQUEEZE, 0.0)
        order[:5] += self.trim
        return order

    @property
    def joints(self):
        return self.read + self.correction

    @property
    def behind(self):
        return self.joints - self.expected

    def add_picture(self, stamp, picture):
        """A picture (BGR) of the wrist camera; kept when the arm stands still in front of the crate for it."""
        if self.wanted is not None and stamp >= self.wanted and self.picture is None:
            self.picture = picture, min(self.history, key=lambda h: abs(h[0] - stamp))[1]

    # ------------------------------------------------------------ movements

    def _rest(self, seconds):
        end = self.now + seconds
        while self.now < end:
            yield

    def _wait(self, future):
        while not future.done():
            yield
        return future.result()

    def _go(self, q, speed, watch=True, holding=False):
        """Straight joint line, slow at both ends. `watch`: a blocked joint raises Jam. `holding`: an apple that is lost raises Slipped."""
        a, b, start, blocked = self.last, np.array(q, float), self.now, 0.0
        seconds, before = max(0.15, 1.5 * np.abs(b - a).max() / speed), self.now
        while (s := (self.now - start) / seconds) < 1:
            self.target = a + (3 * s**2 - 2 * s**3) * (b - a)
            yield
            blocked = blocked + self.now - before if np.abs(self.behind[:5]).max() > BLOCKED else 0.0
            before = self.now
            if watch and blocked > FOR:
                self.last = self.joints
                raise Jam
            if holding and self.lost_for > 0.2:
                self.last = self.target.copy()
                raise Slipped
        self.target = self.last = b

    def _look(self, poses):
        """Apples in the crate: (x, y, z, diameter) each."""
        self.phase, shots = 'look', []
        for k in poses:
            yield from self._go(self.looks[k], FREE, watch=False)
            self.picture, self.wanted = None, self.now + SETTLE
            while self.picture is None and self.now < self.wanted + 5.0:
                yield
            if self.picture is not None:
                shots.append(self.picture)
            self.wanted = None
        self.phase = 'think'
        if len(shots) < len(poses):
            raise RuntimeError('no picture from the wrist camera')
        known = self.known_joints or len(shots) < len(ALL)
        apples, correction = yield from self._wait(self.see(shots, self.correction if known else None))
        if not known:
            self.correction, self.known_joints = np.array(correction, float), True
            self.last = self.expected = self.target = self.joints
        return [[*map(float, a[:3]), 2 * float(a[3])] for a in apples]

    def _grasp(self, apples, failed):
        """A way to take one apple and put it down in the first row that has room, or None."""
        free = [k for k in range(len(self.spots)) if k not in self.used]
        row = [k for k in free if abs(self.spots[k][0] - self.spots[free[0]][0]) < ROW]
        skip = [k for k, a in enumerate(apples) if any(np.linalg.norm(np.subtract(a[:3], f)) < AGAIN for f in failed)]
        tries = [(deep, skipped, row) for skipped in ([skip, []] if skip else [[]]) for deep in DEEP]
        if len(free) > len(row):
            tries.append((DEEP[0], [], free))
        for deep, skipped, places in tries:
            self.seed += 1
            answer = yield from self._wait(self.plan(
                apples=apples, start=self.last.tolist(), folded=self.looks[0].tolist(), ground=[self.spots[k] for k in places], laid=self.laid,
                deep=deep, skip=skipped, seed=self.seed))
            if answer is not None:
                return {**answer, 'spot': places[answer['spot']]}
        return None

    def _take(self, plan):
        """'out', or why the apple is not on the ground: 'missed', 'slipped', 'jammed'."""
        passed, wide, lifting, self.detail = [plan['go'][0]], plan['down'][5], False, {}
        self.phase = 'reach'
        try:
            for q in plan['go'][1:]:
                yield from self._go(q, FREE)
                passed.append(q)
            yield from self._go(plan['down'], DOWN)
            yield from self._rest(0.4)
            jaw = np.array(plan['down'], float)
            while not self.holding and jaw[5] > 0.05:
                jaw[5] -= 0.01
                self.target = jaw.copy()
                yield
            jaw[5] = self.joints[5] - SQUEEZE
            self.squeezing, self.target = True, jaw.copy()
            yield from self._rest(0.6)
            self.last = self.target
            if not self.holding:
                if self.joints[5] < CLOSED:
                    raise Missed
                self.lost_for = -0.5            # something keeps the jaw open, maybe an apple pressed against a board: the way up will tell
            lifting, self.phase = True, 'carry'
            for q in [plan['up'], *plan['carry'][1:]]:
                yield from self._go([*q[:5], jaw[5]], CARRY, holding=True)
                passed.append([*q[:5], wide])
            self.phase = 'lay'
            try:
                yield from self._go([*plan['lower'][:5], jaw[5]], DOWN, holding=True)
            except Jam:
                pass                            # the ground is higher here: the apple is on it
            yield from self._rest(0.3)
            self.squeezing = False
            yield from self._go([*self.last[:5], plan['open'][5]], 1.0, watch=False)
            yield from self._rest(0.3)
            yield from self._go(plan['away'], DOWN, watch=False)
            for q in plan['home'][1:]:
                yield from self._go(q, FREE)
            return 'out'
        except (Jam, Slipped, Missed) as problem:
            what = {Jam: 'jammed', Slipped: 'slipped', Missed: 'missed'}[type(problem)]
            if self.phase == 'lay':             # on the ground, or a few centimetres above its place
                what = 'out'
            place = self.grip(self.joints)
            self.detail = dict(phase=self.phase, poses=len(passed) - len(plan['go']), jaw=float(np.degrees(self.joints[5])), holding=self.holding,
                               place=np.round(place, 3).tolist(), behind=np.round(self.behind, 3).tolist())
            if what == 'slipped' and place[0] > FRONT:
                self.dropped += 1
                self.laid.append([float(place[0]), float(place[1]), 0.045, 0.09])
            if what == 'jammed' and self.holding and lifting:
                for q in [*passed[len(plan['go']):][::-1], plan['up']]:        # back over the crate with the apple
                    yield from self._go([*q[:5], self.last[5]], CARRY, watch=False)
                passed = passed[:len(plan['go'])]
            self.squeezing = False
            yield from self._go([*self.last[:5], wide], 3.0, watch=False)
            yield from self._rest(0.3)
            if what == 'missed':
                yield from self._go(plan['down'], FREE, watch=False)
            for q in passed[::-1]:
                yield from self._go(q, CARRY, watch=False)
            return what

    # ------------------------------------------------------------ the whole work

    def _empty(self):
        failed, wrong, tight, full = [], 0, 0, True
        while True:
            apples = yield from self._look(ALL if full else SOME if self.left <= FEW else MOST)
            believed = max(0, self.in_crate - len(self.used) - self.dropped)
            self.left = len(apples)
            if not full and (not apples or len(apples) < believed):
                full = True                     # one is hidden, or taken with its neighbour for a large one
                continue
            if full:                            # all that can be known: the count is wrong, or an apple is well hidden
                self.in_crate = len(apples) + len(self.used) + self.dropped
            full = False
            if not apples:
                self.message = 'crate empty'
                break
            free = len(self.spots) - len(self.used)
            if not free:
                self.message = 'no place left'
                break
            if self.canceled or wrong >= MISSES or tight >= NO_WAY:
                self.message = 'canceled' if self.canceled else f'{len(apples)} apples cannot be taken'
                break
            plan = yield from self._grasp(apples, failed)
            if plan is None:
                self.log.append(dict(t=self.now, what='no way in', seen=apples))
                if self.used and free <= LAST:              # the arm does not reach the last places from here: the robot has to move
                    self.message = 'no place left'
                    break
                tight, full = tight + 1, True
                continue
            tight, start, apple = 0, self.now, apples[plan['index']]
            what = yield from self._take(plan)
            self.log.append(dict(t=self.now, what=what, seen=apples, taken=apple, spot=plan['spot'], seconds=self.now - start, room=plan['room'], **self.detail))
            if what == 'out':
                self.used.append(plan['spot'])
                self.laid.append([*self.spots[plan['spot']], apple[3] / 2, apple[3]])
                self.left -= 1
                failed, wrong = [], 0
            else:
                failed, wrong = [*failed, apple[:3]], wrong + 1
        self.phase = 'fold'
        yield from self._go(self.folded, FREE, watch=False)
        yield from self._rest(0.5)
