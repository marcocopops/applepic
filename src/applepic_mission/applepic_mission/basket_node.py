"""ROS node: the basket sensor (a scale on the real robot) and the unloading at the depot.

Counts the apples lying in the basket from the true poses of the simulation. It takes no part in picking: the arm drops the apples in
the basket (`applepic_skills`). Parameter `source`: `gz` (`/world/<world>/pose/info`; unloading takes the apples out of the simulation)
or `ros` (realistic world: `/world/poses`; unloading lays them on a heap near the depot with `/world/place`).

Publishes:  /basket/count (std_msgs/Int32, latched), /basket/full (std_msgs/Bool, latched),
            /basket/picked (std_msgs/String): name of each apple the first time it is in the basket, for the scoring.
Services:   /basket/unload (std_srvs/Trigger): empty the basket (the mission calls it at the depot); answers once the apples are gone.
"""
import subprocess
import threading
import time
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from applepic_mission.basket import Basket, heap_place, on_heap, to_frame

PERIOD = 0.05    # s, simulated, between two counts


class BasketNode(Node):

    def __init__(self):
        super().__init__('basket')
        gp = self.get_parameter
        self.declare_parameter('world', 'orchard')
        self.declare_parameter('robot', 'applepic')
        self.declare_parameter('source', 'gz')
        self.declare_parameter('depot', [0.0, 0.0])         # for the heap, source `ros` only
        self.declare_parameter('apple_prefix', 'apple_')
        self.declare_parameter('capacity', 10)
        # Inside of the crate (URDF basket_link) for the centre of an apple; the top allows for an apple resting on others.
        self.declare_parameter('low', [-0.235, -0.25, 0.16])
        self.declare_parameter('high', [0.150, 0.25, 0.32])
        self.world, self.robot, self.prefix = (gp(n).value for n in ('world', 'robot', 'apple_prefix'))
        self.basket = Basket(gp('low').value, gp('high').value, int(gp('capacity').value))
        self.lock = threading.Lock()
        self.last = None            # simulated time of the last count
        self.present = set()        # apples in gz
        self.shown = None           # last count published
        self.unfinished = []        # apples of an unloading that failed

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.count_pub = self.create_publisher(Int32, '/basket/count', latched)
        self.full_pub = self.create_publisher(Bool, '/basket/full', latched)
        self.picked_pub = self.create_publisher(String, '/basket/picked', 10)
        self.create_service(Trigger, '/basket/unload', self._on_unload)
        self.depot = gp('depot').value
        self.placed = 0             # apples on the heap
        if gp('source').value == 'ros':
            self.gz = None
            self.place_pub = self.create_publisher(TransformStamped, '/world/place', 100)
            self.create_subscription(TFMessage, '/world/poses', self._on_transforms, 10,
                                     callback_group=MutuallyExclusiveCallbackGroup())     # they go on coming while an unloading waits
        else:
            self.gz = GzNode()
            topic = f'/world/{self.world}/pose/info'
            if not self.gz.subscribe(Pose_V, topic, self._on_poses):
                self.get_logger().error(f'cannot subscribe to gz topic {topic}')
        self._publish(0)

    def _on_poses(self, msg):
        # Called from a gz-transport thread.
        now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        if self.last is not None and 0 <= now - self.last < PERIOD:
            return
        self.last = now
        robot = next((p for p in msg.pose if p.name == self.robot), None)
        if robot is not None:
            apples = {p.name: p.position for p in msg.pose if p.name.startswith(self.prefix)}
            self._count(robot, apples, set(apples), now)

    def _on_transforms(self, msg):
        poses = {t.child_frame_id: t.transform for t in msg.transforms}
        if 'base_footprint' not in poses:
            return
        base, stamp = poses['base_footprint'], msg.transforms[0].header.stamp
        apples = {name: pose.translation for name, pose in poses.items() if name.startswith(self.prefix)}
        present = {name for name, p in apples.items() if not on_heap(self.depot, p.x, p.y)}
        self._count(SimpleNamespace(position=base.translation, orientation=base.rotation), apples, present, stamp.sec + 1e-9 * stamp.nanosec)

    def _count(self, robot, apples, present, now):
        apples = {name: to_frame(robot, place) for name, place in apples.items()}
        with self.lock:
            self.present = present
            new = self.basket.update(apples, now)
            count = self.basket.count
        for name in new:
            self.get_logger().info(f'{name} in the basket ({count}/{self.basket.capacity})')
            self.picked_pub.publish(String(data=name))
        self._publish(count)

    def _publish(self, count):
        if count == self.shown:
            return
        if self.shown is not None and count < self.shown:
            self.get_logger().info(f'basket: {self.shown} -> {count}')
        self.shown = count
        self.count_pub.publish(Int32(data=count))
        self.full_pub.publish(Bool(data=count >= self.basket.capacity))

    def _on_unload(self, request, response):
        with self.lock:
            names = self.unfinished + self.basket.unload()
        self._publish(0)
        left = self._take_out(names)
        self.unfinished = names if left else []      # the mission asks again
        response.success = not left
        response.message = f'unloaded {len(names)} apples (total {len(self.basket.unloaded)})'
        if left:
            response.message += f', still there: {", ".join(left)}'
        self.get_logger().info(response.message)
        return response

    def _take_out(self, names):
        """Take the unloaded apples away and return those that are still there: the unloading ends when they are gone."""
        with self.lock:
            left = [name for name in names if name in self.present]
        for _ in range(5):          # asked again when there is no answer (busy simulation)
            if not left:
                break
            (self._remove if self.gz else self._lay_down)(left)
            deadline = time.monotonic() + 2.0
            while left and time.monotonic() < deadline:
                time.sleep(0.05)
                with self.lock:
                    left = [name for name in left if name in self.present]
        return left

    def _remove(self, names):
        # `gz service` in subprocesses: GzNode.request keeps the GIL while it waits.
        requests = [subprocess.Popen(
            ['gz', 'service', '-s', f'/world/{self.world}/remove', '--reqtype', 'gz.msgs.Entity',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for name in names]
        for request in requests:
            request.wait()

    def _lay_down(self, names):
        for name in names:
            msg = TransformStamped(child_frame_id=name)
            t = msg.transform.translation
            t.x, t.y = heap_place(self.depot, self.placed)
            t.z = 0.10              # the ground is uneven: it falls by a few centimetres
            msg.transform.rotation.w = 1.0
            self.placed += 1
            self.place_pub.publish(msg)


def main():
    rclpy.init()
    node = BasketNode()
    try:
        # With gz the poses come in a thread of their own, and /clock 1000 times per second: too much for several threads.
        rclpy.spin(node, executor=SingleThreadedExecutor() if node.gz else MultiThreadedExecutor(num_threads=2))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
