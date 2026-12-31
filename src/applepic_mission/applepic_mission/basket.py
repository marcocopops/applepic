"""Pure-Python model of the basket sensor: which apples lie in the basket (no rclpy, no Gazebo)."""

HEAP = (-2.6, -2.6)         # m, first apple of the heap from the depot, in a corner of the ground where no path goes
HEAP_STEP, HEAP_ROW = 0.15, 10


def heap_place(depot, index):
    """(x, y) of the unloaded apple number `index`, in rows. For a world that cannot remove an apple."""
    return (depot[0] + HEAP[0] + HEAP_STEP * (index % HEAP_ROW), depot[1] + HEAP[1] + HEAP_STEP * (index // HEAP_ROW))


def on_heap(depot, x, y, margin=0.3):
    """True for an apple lying on the heap (`margin`: it may have rolled a little)."""
    dx, dy = x - depot[0] - HEAP[0], y - depot[1] - HEAP[1]
    return -margin <= dx <= HEAP_STEP * HEAP_ROW + margin and -margin <= dy <= 5 * HEAP_STEP + margin


def to_frame(frame, point):
    """`point` (x, y, z) in the frame of the pose `frame` (position, orientation), as in gz messages."""
    q, p = frame.orientation, frame.position
    v = (point.x - p.x, point.y - p.y, point.z - p.z)
    # Rotation by the inverse of the unit quaternion: v + 2 u x (u x v + w v), with u = -(x, y, z).
    u = (-q.x, -q.y, -q.z)

    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    inner = tuple(c + q.w * e for c, e in zip(cross(u, v), v))
    return tuple(e + 2 * c for e, c in zip(v, cross(u, inner)))


class Basket:
    """Apples inside the box `low`..`high` (robot frame, metres) for `settle` seconds are in the basket."""

    def __init__(self, low, high, capacity=10, settle=0.3):
        if capacity <= 0:
            raise ValueError('capacity must be positive')
        self.low, self.high = tuple(low), tuple(high)
        self.capacity = capacity
        self.settle = settle
        self.since = {}             # apple in the box -> time it came in
        self.contents = set()
        self.unloaded = set()       # taken out at the depot
        self.reported = set()       # apples that were in the basket at least once

    @property
    def count(self):
        return len(self.contents)

    @property
    def full(self):
        return self.count >= self.capacity

    def update(self, apples, time):
        """`apples`: name -> (x, y, z) in the robot frame. Return the names that are in for the first time."""
        inside = {name for name, point in apples.items() if name not in self.unloaded
                  and all(a < p < b for a, p, b in zip(self.low, point, self.high))}
        self.since = {name: self.since.get(name, time) for name in inside}
        self.contents = {name for name, since in self.since.items() if time - since >= self.settle}
        new = sorted(self.contents - self.reported)
        self.reported |= self.contents
        return new

    def unload(self):
        """Empty the basket; return the names of the apples it held."""
        names = sorted(self.contents)
        self.unloaded |= self.contents
        self.since, self.contents = {}, set()
        return names
