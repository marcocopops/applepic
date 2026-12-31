"""Movement of the arm to the pose where its camera sees the apple, and back when there is nothing to pick (no ROS here)."""
import numpy as np


class Look:
    """Call `step` at each joint state; give the pictures it `wants` to `add`. Ends with `measured`, or `failure` and `folded`.

    Straight joint lines, checked against the robot and full crates by learning/scripts/r3_look_poses.py.
    """

    def __init__(self, folded, pose, low=False, speed=1.6, pictures=3, timeout=1.5, patience=0.5, longest=8.0):
        """`folded`, `pose`: joint angles. `speed`: fastest joint, rad/s. `timeout`: s, without enough pictures of the apple.

        `patience`: s, an arm that stands still for that long at the end of a movement has arrived, even beside its target: servos bend under
        the weight of the arm. The apple is measured from the joint angles, not from the target.
        `longest`: s, a movement ends after that, whatever the joints do: an arm that trembles must not keep the robot waiting for ever.
        `low`: the arm starts near the ground, after a miss. It goes up to `pose` before it folds, whatever happens.
        """
        self.folded_pose, self.pose = np.array(folded, float), np.array(pose, float)
        self.low, self.speed, self.pictures, self.timeout, self.patience = low, speed, pictures, timeout, patience
        self.longest = longest
        self.stopped_since = None     # the movement is over and the joints do not turn
        self.position = None          # joint angles, measured
        self.measured, self.failure, self.folded = None, '', False
        self.line = None              # movement under way: from, to, start time
        self.still_since = None       # the arm stands still in front of the apple since then
        self.seen, self.back = [], False

    def step(self, position, velocity, now):
        """Joint targets [rad]."""
        self.position = np.asarray(position, float)
        if self.line is None:
            self.line = self.position, self.pose, now
        target, done = self._follow(now)
        if self.failure and not self.back and (done or not self.low):
            self.back, self.line = True, (target, self.folded_pose, now)
            target, done = self._follow(now)
        stopped = done and np.abs(np.asarray(velocity)[:5]).max() < 0.03
        self.stopped_since = (self.stopped_since or now) if stopped else None
        still = stopped and (np.abs(self.position - target)[:5].max() < 0.03 or now - self.stopped_since >= self.patience)
        still = still or now - self.line[2] > self.longest
        if self.back:
            self.folded = bool(still)
        elif still and self.still_since is None:
            self.still_since = now
        elif self.still_since is not None:
            if len(self.seen) >= self.pictures:
                self.measured = np.median(self.seen, axis=0)
            elif now - self.still_since > self.timeout:
                self.give_up('apple not seen')
        return target

    def _follow(self, now):
        """Target on the line, slow at both ends, and whether its end is reached."""
        a, b, start = self.line
        s = min(1.0, (now - start) / max(0.1, 1.5 * np.abs(b - a).max() / self.speed))
        return a + (3 * s**2 - 2 * s**3) * (b - a), s >= 1.0

    def wants(self, stamp):
        """Whether the picture taken at `stamp` shows the zone from the final pose."""
        return self.still_since is not None and not self.failure and self.measured is None and stamp >= self.still_since

    def add(self, apple):
        """`apple`: x, y, z, radius measured in one picture, None if it is not there."""
        if apple is not None:
            self.seen.append(apple)

    def give_up(self, reason):
        self.failure = self.failure or reason
