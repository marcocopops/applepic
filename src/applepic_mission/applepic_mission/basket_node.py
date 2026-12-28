"""ROS node: the basket sensor (a scale on the real robot) and the unloading at the depot.

Counts the apples lying in the basket from the poses gz gives (`/world/<world>/pose/info`). It takes no part in picking:
the arm drops the apples in the basket (`applepic_skills`). Unloading takes the apples out of the simulation.

Publishes:  /basket/count (std_msgs/Int32, latched), /basket/full (std_msgs/Bool, latched),
            /basket/picked (std_msgs/String): name of each apple the first time it is in the basket, for the scoring.
Services:   /basket/unload (std_srvs/Trigger): empty the basket (the mission calls it at the depot); answers once the apples are gone.
"""
import subprocess
import threading
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

from applepic_mission.basket import Basket, to_frame

PERIOD = 0.05    # s, simulated, between two counts


class BasketNode(Node):

    def __init__(self):
        super().__init__('basket')
        gp = self.get_parameter
        self.declare_parameter('world', 'orchard')
        self.declare_parameter('robot', 'applepic')
        self.declare_parameter('apple_prefix', 'apple_')
        self.declare_parameter('capacity', 10)
        # Inside of the basket for the centre of an apple; the top allows for an apple resting on others.
        self.declare_parameter('low', [0.02, -0.19, 0.25])
        self.declare_parameter('high', [0.30, 0.19, 0.37])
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
        if robot is None:
            return
        apples = {p.name: to_frame(robot, p.position) for p in msg.pose if p.name.startswith(self.prefix)}
        with self.lock:
            self.present = set(apples)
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
            response.message += f', still in gz: {", ".join(left)}'
        self.get_logger().info(response.message)
        return response

    def _take_out(self, names):
        """Remove the unloaded apples from gz and return those that are still there: the unloading ends when they are gone."""
        with self.lock:
            left = [name for name in names if name in self.present]
        for _ in range(5):          # asked again when there is no answer (busy simulation)
            # `gz service` in subprocesses: GzNode.request keeps the GIL while it waits.
            requests = [subprocess.Popen(
                ['gz', 'service', '-s', f'/world/{self.world}/remove', '--reqtype', 'gz.msgs.Entity',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for name in left]
            for request in requests:
                request.wait()
            deadline = time.monotonic() + 2.0
            while left and time.monotonic() < deadline:
                time.sleep(0.05)
                with self.lock:
                    left = [name for name in left if name in self.present]
            if not left:
                break
        return left


def main():
    rclpy.init()
    node = BasketNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
