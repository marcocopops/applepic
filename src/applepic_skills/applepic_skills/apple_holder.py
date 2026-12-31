"""ROS node, simulation only: hold an apple in the gripper of the Gazebo robot.

Gazebo lets a sphere slip out of two flat fingers, so the apple is attached to the gripper (DetachableJoint) while both
fingers touch it (contact sensors) and the jaw is told to squeeze, and freed when one of these ends (see grip.py). On
the real robot, friction holds the apple and the load of the gripper servo gives /gripper/holding.

Subscribes: gz contact sensors /gripper/fixed_contact and /gripper/moving_contact; /joint_states and
            /arm_controller/commands, to know whether the jaw squeezes.
Publishes:  /gripper/holding (std_msgs/Bool).
"""
import subprocess
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray

from applepic_skills.grip import Grip


class AppleHolder(Node):

    def __init__(self):
        super().__init__('apple_holder')
        self.declare_parameter('world', 'orchard')
        self.declare_parameter('robot', 'applepic')
        self.declare_parameter('apple_prefix', 'apple_')
        self.declare_parameter('attach', True)      # false: friction only, to compare
        self.world, self.robot, self.prefix = (
            self.get_parameter(name).value for name in ('world', 'robot', 'apple_prefix'))
        self.attach = self.get_parameter('attach').value
        self.lock = threading.Lock()
        self.grip = Grip()
        self.joints = {}            # apple -> (attach publisher, detach publisher) of its DetachableJoint
        self.holding = self.create_publisher(Bool, '/gripper/holding', 10)
        self.poses = f'/world/{self.world}/pose/info'
        self._wait_for_gazebo([self.poses, '/gripper/fixed_contact', '/gripper/moving_contact'])
        self.gz = GzNode()
        for finger in ('fixed', 'moving'):
            self.gz.subscribe(Contacts, f'/gripper/{finger}_contact',
                              lambda msg, finger=finger: self._on_contacts(finger, msg))
        self.robot_id = None
        self.gz.subscribe(Pose_V, self.poses, self._on_poses)
        self.jaw_target = 0.0
        self.create_subscription(Float64MultiArray, '/arm_controller/commands', self._on_command, 1)
        self.create_subscription(JointState, '/joint_states', self._update, 1)

    def _wait_for_gazebo(self, topics):
        """Without this wait, no apple was ever held in 2 starts out of 12: probably a gz subscription lost before its topic existed."""
        while rclpy.ok():
            try:
                known = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=5).stdout.split()
            except subprocess.TimeoutExpired:
                continue
            if set(topics) <= set(known):
                return
            time.sleep(0.2)

    def _on_poses(self, msg):
        """Only for the entity number of the robot: gz ignores a name in the request that adds a plugin."""
        for pose in msg.pose:
            if pose.name == self.robot:
                self.robot_id = pose.id

    def _on_contacts(self, finger, msg):
        # Called from a gz-transport thread.
        time = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        with self.lock:
            for contact in msg.contact:
                for collision in (contact.collision1, contact.collision2):
                    model = collision.name.split('::')[0]
                    if model.startswith(self.prefix):
                        self.grip.touch(finger, model, time)

    def _on_command(self, msg):
        self.jaw_target = msg.data[5]

    def _update(self, msg):
        if self.robot_id is None:
            return
        if self.poses:
            self.gz.unsubscribe(self.poses)
            self.poses = None
        now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        squeezing = self.jaw_target < msg.position[msg.name.index('gripper')]
        with self.lock:
            change = self.grip.update(now, squeezing)
            held = self.grip.apple is not None
        if change:
            self.get_logger().info(f'{change[0]} {change[1]} at {now:.3f}')
        if change and self.attach:
            getattr(self, f'_{change[0]}')(change[1])
        self.holding.publish(Bool(data=held))

    def _attach(self, apple):
        if apple in self.joints:
            self.joints[apple][0].publish(Empty())
            return
        topics = [f'/apple_holder/{apple}/{action}' for action in ('attach', 'detach')]
        self.joints[apple] = [self.gz.advertise(topic, Empty) for topic in topics]
        # A DetachableJoint attaches as soon as it is loaded: one is added at the first grasp of each apple.
        request = EntityPlugin_V()
        request.entity.id, request.entity.type = self.robot_id, Entity.MODEL
        plugin = request.plugins.add()
        plugin.name, plugin.filename = 'gz::sim::systems::DetachableJoint', 'gz-sim-detachable-joint-system'
        plugin.innerxml = (f'<parent_link>gripper_link</parent_link><child_model>{apple}</child_model>'
                           f'<child_link>link</child_link>'
                           f'<attach_topic>{topics[0]}</attach_topic><detach_topic>{topics[1]}</detach_topic>')
        ok, reply = self.gz.request(f'/world/{self.world}/entity/system/add', request, EntityPlugin_V, Boolean, 1000)
        if not (ok and reply.data):
            self.get_logger().error(f'gz did not confirm the attachment of {apple}')

    def _detach(self, apple):
        self.joints[apple][1].publish(Empty())


def main():
    rclpy.init()
    node = AppleHolder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
