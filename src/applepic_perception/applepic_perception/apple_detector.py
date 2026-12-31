"""ROS node: detect red apples and tree trunks in the camera image and publish their positions.

Subscribes: /camera/image_raw, /camera/camera_info, TF (target_frame -> robot_frame -> camera),
            /imu (its pitch and roll only: on uneven ground the robot leans, and the camera with it; without /imu, a level robot).
Publishes:  /apples/detections (geometry_msgs/PoseArray in target_frame),
            /trees/trunks (geometry_msgs/PoseArray in robot_frame: trunk axes on the ground,
            relative to the robot so that the localization can use them as measurements),
            /apples/debug_image (sensor_msgs/Image, annotated).
"""
from collections import deque

from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
import tf2_ros

from applepic_perception.detector import HsvParams, annotate, detect_apples
from applepic_perception.projection import (
    pixel_to_ray, project_pixel_to_plane, quaternion_to_matrix, ray_hits_box, tilt_matrix, width_on_plane)
from applepic_perception.trunk import detect_trunks


class AppleDetector(Node):

    def __init__(self):
        super().__init__('apple_detector')
        defaults = HsvParams()
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('apple_radius', 0.04)   # apple centers lie on z = apple_radius
        self.declare_parameter('min_width', 0.03)      # m, half of the smallest apple: specks of bare soil near the robot are smaller
        self.declare_parameter('trunk_min_ahead', 0.5)      # m ahead of the wheel axis: nearer, the brown is that of the robot's own boards
        self.declare_parameter('max_range', 3.0)       # m, horizontal distance from the camera
        # Crate in robot_frame: the camera sees the apples stored at the front of it.
        self.declare_parameter('crate_low', [-0.24, -0.25, 0.15])
        self.declare_parameter('crate_high', [0.15, 0.25, 0.26])
        self.declare_parameter('use_tilt', True)
        self.declare_parameter('sat_min', defaults.sat_min)
        self.declare_parameter('val_min', defaults.val_min)
        self.declare_parameter('min_area', defaults.min_area)
        self.declare_parameter('publish_debug_image', True)
        self.params = HsvParams(
            sat_min=self.get_parameter('sat_min').value,
            val_min=self.get_parameter('val_min').value,
            min_area=float(self.get_parameter('min_area').value),
        )
        self.target_frame = self.get_parameter('target_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.plane_z = float(self.get_parameter('apple_radius').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.trunk_min_ahead = float(self.get_parameter('trunk_min_ahead').value)
        self.min_width = float(self.get_parameter('min_width').value)
        self.crate = self.get_parameter('crate_low').value, self.get_parameter('crate_high').value
        self.debug = bool(self.get_parameter('publish_debug_image').value)

        self.bridge = CvBridge()
        self.K = None
        self.tilts = deque(maxlen=100)      # (stamp [s], rotation matrix), about 2 s
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PoseArray, '/apples/detections', 10)
        self.trunk_pub = self.create_publisher(PoseArray, '/trees/trunks', 10)
        self.debug_pub = self.create_publisher(Image, '/apples/debug_image', 1)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info, 1)
        self.create_subscription(Image, '/camera/image_raw', self._on_image, 1)
        if self.get_parameter('use_tilt').value:
            self.create_subscription(Imu, '/imu', self._on_imu, 20)

    def _on_info(self, msg):
        self.K = list(msg.k)

    def _on_imu(self, msg):
        q = msg.orientation
        self.tilts.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, tilt_matrix(q.x, q.y, q.z, q.w)))

    def _leaning_camera_pose(self, stamp, robot):
        """Pose of the camera in the target frame. The localization is flat (x, y, heading): the lean of the robot is added to it."""
        base = self._camera_pose(self.robot_frame, stamp)
        if base is None or robot is None:
            return None
        turn, place = base
        if self.tilts:
            t = Time.from_msg(stamp).nanoseconds * 1e-9
            turn = turn @ min(self.tilts, key=lambda tilt: abs(tilt[0] - t))[1]
        return turn @ robot[0], tuple(np.asarray(place) + turn @ np.asarray(robot[1]))

    def _camera_pose(self, frame, stamp, target=None):
        target = target or self.target_frame
        try:
            tf = self.tf_buffer.lookup_transform(target, frame, Time.from_msg(stamp))
        except tf2_ros.ExtrapolationException:
            # Image newer than the last TF: fall back to the latest transform.
            try:
                tf = self.tf_buffer.lookup_transform(target, frame, Time())
            except tf2_ros.TransformException:
                return None
        except tf2_ros.TransformException:
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return quaternion_to_matrix(q.x, q.y, q.z, q.w), (p.x, p.y, p.z)

    def _on_image(self, msg):
        if self.K is None:
            return
        robot = self._camera_pose(msg.header.frame_id, msg.header.stamp, self.robot_frame)
        pose = self._leaning_camera_pose(msg.header.stamp, robot)
        if pose is None:
            self.get_logger().warn(
                f'no TF {self.target_frame} -> {msg.header.frame_id}',
                throttle_duration_sec=5.0)
            return
        rot, trans = pose
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        detections = detect_apples(img, self.params)

        out = PoseArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.target_frame
        labels = []
        for d in detections:
            if ray_hits_box(robot[0] @ pixel_to_ray(d.u, d.v, self.K), robot[1], *self.crate):
                labels.append('in the crate')
                continue
            if width_on_plane(d.u, d.v, d.radius, self.K, rot, trans, self.plane_z) < self.min_width:
                labels.append('too small')
                continue
            hit = project_pixel_to_plane(
                d.u, d.v, self.K, rot, trans, plane_z=self.plane_z, max_range=self.max_range)
            if hit is None:
                labels.append('')
                continue
            p = Pose()
            p.position.x, p.position.y, p.position.z = hit[0], hit[1], self.plane_z
            p.orientation.w = 1.0
            out.poses.append(p)
            labels.append(f'{hit[0]:.2f},{hit[1]:.2f}')
        self.pub.publish(out)
        self._publish_trunks(msg, img)

        if self.debug and self.debug_pub.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(annotate(img, detections, labels), encoding='bgr8')
            dbg.header = msg.header
            self.debug_pub.publish(dbg)

    def _publish_trunks(self, msg, img):
        pose = self._camera_pose(msg.header.frame_id, msg.header.stamp, self.robot_frame)
        if pose is None:
            return
        out = PoseArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.robot_frame
        for x, y in detect_trunks(img, self.K, pose[0], np.array(pose[1])):
            if x < self.trunk_min_ahead:
                continue
            p = Pose()
            p.position.x, p.position.y = x, y
            p.orientation.w = 1.0
            out.poses.append(p)
        if out.poses:
            self.trunk_pub.publish(out)


def main():
    rclpy.init()
    node = AppleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
