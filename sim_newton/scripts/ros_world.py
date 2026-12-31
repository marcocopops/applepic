#!/usr/bin/env python3
"""ROS node: the realistic world with the topics of the Gazebo one. Started by applepic_bringup/launch/sim_newton.launch.py.

Subscribes: /cmd_vel, /arm_controller/commands.
Publishes:  /clock, /odom + TF odom -> base_footprint (true pose), /wheel_odom, /joint_states, /imu, /gps/raw, /bumper,
            /camera/..., /wrist_camera/... : same names, types and frames as Gazebo.
            /gripper/holding (std_msgs/Bool): both fingers touch the same apple. Nothing holds it but friction.
For the scoring and the tests only:
            /world/poses (tf2_msgs/TFMessage): true poses of the robot and of the apples.
            /world/place (geometry_msgs/TransformStamped): puts the apple `child_frame_id` somewhere, at rest.

Physics and topics run in the main thread; the pictures are made in another one, from the poses of the moment they are stamped with. The
simulation waits for a picture that is late instead of skipping it.
"""
import argparse
import array
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import yaml

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contact, Contacts
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, NavSatFix
from std_msgs.msg import Bool, Float64MultiArray
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from applepic_newton import ROOT  # noqa: E402
from applepic_newton.orchard import look_at, Orchard, robot_cameras  # noqa: E402
from applepic_newton.physics import BUMPER, JOINTS, PAD_FRICTION, RATE, WHEELS, World  # noqa: E402
from applepic_newton.urdf import expand, Robot  # noqa: E402

sys.path.insert(0, str(ROOT / 'src' / 'applepic_navigation'))
from applepic_navigation.gps import enu_to_geodetic  # noqa: E402

BLOCK = 4                                       # physics steps between two rounds of messages: 120 Hz, the rate of the arm targets
EVERY = {'odom': 4, 'wheel_odom': 6, 'imu': 2, 'gps': 12, 'bumper': 6, 'poses': 6, 'images': 12}       # rounds: 30, 20, 60, 10, 20, 20, 10 Hz
WHEEL_RADIUS, WHEEL_SEPARATION = 0.125, 0.56
SPEEDS, ACCELERATIONS = (1.0, 2.0), (1.0, 3.0)  # linear, angular: limits of the DiffDrive of the xacro
GYRO_NOISE, GYRO_BIAS = 0.005, 0.0005           # rad/s, those of the xacro
TILT_NOISE, TILT_BIAS = np.radians(0.2), 0.5    # rad, deg: errors on the pitch and the roll of a cheap IMU (standard deviations, the bias is drawn once per run), assumed
SKY = 3000.0


def yaw_of(matrix):
    return float(np.arctan2(matrix[1, 0], matrix[0, 0]))


class RosWorld(Node):

    def __init__(self, args):
        super().__init__('newton_world')
        self.args, self.tick, self.command = args, 0, (0.0, 0.0)
        self.speed = np.zeros(2)
        self.joint_bias = np.append(args.joint_error * np.random.default_rng([13, args.seed or 0]).choice([-1, 1], 5), 0.0)       # true angle - angle read
        out = args.out
        out.mkdir(parents=True, exist_ok=True)
        orchard = Orchard(args.config, args.trees, args.bench, args.seed, args.depot)
        self.apples = [a.name for a in orchard.apples]
        (out / 'apples.yaml').write_text(yaml.safe_dump(orchard.manifest(), sort_keys=False))
        robot = Robot.read(expand(out / 'applepic.urdf'))
        self.world = World(robot, orchard.config, orchard.apples, orchard.ground, args.start, orchard.field, pad_friction=args.pad_friction)
        self.world.free_foam()
        self.world.step(RATE // 2)                      # the robot and the apples settle before the time starts
        self.antenna = robot.place['gps_link']
        self.center_of_mass = self.world.model.body_com.numpy()[self.world.links['base_footprint']]
        self.wheels = self.world.joints(WHEELS)
        self.last_turn = Rotation.from_matrix(self.world.poses()['base_footprint'][:3, :3])
        self.wheel_pose = np.zeros(3)                   # x, y, yaw from the wheels only, from the start pose as in Gazebo
        geo = orchard.config['spherical_coordinates']
        self.datum, self.altitude = (geo['latitude_deg'], geo['longitude_deg']), geo['elevation']
        self.rng = np.random.default_rng(None if args.gps_seed < 0 else args.gps_seed)
        self.gyro_bias = self.rng.normal(0, GYRO_BIAS)
        self.tilt_rng = np.random.default_rng([12, args.seed or 0])                  # its own draws: those of the gyro stay the same
        self.tilt_bias = self.tilt_rng.normal(0, np.radians(args.tilt_bias), 2)

        self.views = robot_cameras(robot)
        if args.view:
            self.views['film'] = dict(body='base_footprint' if args.view_follows else '', offset=look_at(args.view[:3], args.view[3:6]),
                                      width=960, height=540, hfov=args.view[6] if len(args.view) > 6 else 0.9, near=0.05)
            for name in ('film', 'film_head', 'film_wrist'):
                (out / name).mkdir(exist_ok=True)
        with open('/tmp/applepic_ovrtx.lock', 'w') as lock:     # several OVRTX that start together block one another
            fcntl.flock(lock, fcntl.LOCK_EX)
            self.images = None if args.no_images else self._start_images(orchard, robot, out)
        self.log = None
        if args.log:            # every pose at 10 Hz, to film the run afterwards: film_mission.py
            self.logged = ['base_footprint', *sorted(set(self.world.links) - {'base_footprint'})]
            (out / 'poses.json').write_text(json.dumps({'names': self.logged, 'config': str(Path(args.config).resolve()), 'seed': args.seed, 'trees': args.trees, 'rate': 10}))
            self.log = open(out / 'poses.f32', 'wb')
        self.painter, self.painting = ThreadPoolExecutor(1), None

        def publisher(kind, topic, depth=10):
            return self.create_publisher(kind, topic, depth)
        self.pubs = {'clock': publisher(Clock, '/clock'), 'odom': publisher(Odometry, '/odom'), 'tf': publisher(TFMessage, '/tf', 100),
                     'wheel_odom': publisher(Odometry, '/wheel_odom'), 'joints': publisher(JointState, '/joint_states'),
                     'imu': publisher(Imu, '/imu'), 'gps': publisher(NavSatFix, '/gps/raw'), 'bumper': publisher(Contacts, '/bumper'),
                     'holding': publisher(Bool, '/gripper/holding'), 'poses': publisher(TFMessage, '/world/poses')}
        for view, topic in (('head', '/camera'), ('wrist', '/wrist_camera')):
            self.pubs[view] = publisher(Image, topic + '/image_raw', 2), publisher(CameraInfo, topic + '/camera_info', 2)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(Float64MultiArray, '/arm_controller/commands', self._on_arm, 1)
        self.create_subscription(TransformStamped, '/world/place', self._on_place, 10)

    def _start_images(self, orchard, robot, out):
        from applepic_newton.ovrtx_camera import Images, MODES
        from applepic_newton.usd import write_scene
        parts = orchard.parts(robot, out)
        usd = out / 'scene.usdc'
        usd.unlink(missing_ok=True)
        write_scene(usd, parts, self.views, MODES[self.args.renderer], sky=SKY)
        bodies = ({p.body for p in parts} | {v['body'] for v in self.views.values()}) - {''}
        images = Images(usd, sorted(bodies), log=str(out / 'ovrtx.log'))
        images.place(self.world.poses())
        for _ in range(30):                             # moving average of the path tracer
            images.render(list(self.views), 1 / 30)
        return images

    # Orders
    def _on_cmd_vel(self, msg):
        self.command = msg.linear.x, msg.angular.z

    def _on_arm(self, msg):
        if np.isfinite(msg.data).all() and len(msg.data) == len(JOINTS):
            self.world.move_arm(np.array(msg.data) + self.joint_bias)

    def _on_place(self, msg):
        t, q = msg.transform.translation, msg.transform.rotation
        if msg.child_frame_id in self.apples:
            self.world.place(msg.child_frame_id, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    # One round
    def advance(self):
        period = BLOCK / RATE
        wanted = np.clip(self.command, np.negative(SPEEDS), SPEEDS)
        self.speed += np.clip(wanted - self.speed, *(sign * period * np.array(ACCELERATIONS) for sign in (-1, 1)))
        self.world.drive(*self.speed, WHEEL_SEPARATION, WHEEL_RADIUS)
        self.world.step(BLOCK)
        self.tick += 1
        stamp = self.stamp()
        self.pubs['clock'].publish(Clock(clock=stamp))
        contacts = self.world.contacts()
        self.pubs['holding'].publish(Bool(data=self.world.held(contacts) is not None))
        joints = JointState(name=[*WHEELS, *JOINTS])
        joints.header.stamp = stamp
        joints.position = (self.world.joints(joints.name) - np.append([0.0, 0.0], self.joint_bias)).tolist()
        joints.velocity = self.world.joint_speeds(joints.name).tolist()
        self.pubs['joints'].publish(joints)
        self._roll_wheels(np.array(joints.position[:2]), period)
        due = {name for name, rounds in EVERY.items() if self.tick % rounds == 0}
        if due & {'odom', 'gps', 'poses', 'images', 'imu'}:
            poses = self.world.poses()
        for name in sorted(due - {'images'}):
            getattr(self, f'_send_{name}')(stamp, contacts if name == 'bumper' else None if name == 'wheel_odom' else poses)
        if self.log and 'images' in due:                    # one row: time, then x y z qx qy qz qw of each body
            body_q = self.world.state.body_q.numpy()[[self.world.links[n] for n in self.logged]]
            np.append(self.tick * period, body_q.ravel()).astype(np.float32).tofile(self.log)
        if 'images' in due and self.images:
            if self.painting:
                self.painting.result()                  # waits for the last pictures, and raises their errors
            self.painting = self.painter.submit(self._paint, stamp, poses, self.tick)

    def stamp(self):
        nanoseconds = self.tick * BLOCK * 1_000_000_000 // RATE
        return rclpy.time.Time(nanoseconds=nanoseconds).to_msg()

    def _base_speed(self):
        """Speed of the robot in its own frame: vx, vy, yaw rate."""
        qd = self.world.state.body_qd.numpy()[self.world.links['base_footprint']]      # centre of mass, world axes
        turn = self.world.poses()['base_footprint'][:3, :3]
        lever = turn @ self.center_of_mass
        linear = qd[:3] - np.cross(qd[3:], lever)
        return turn.T @ linear, turn.T @ qd[3:]

    def _roll_wheels(self, wheels, period):
        left, right = (wheels - self.wheels) * WHEEL_RADIUS
        self.wheels = wheels
        ahead, turn = (left + right) / 2, (right - left) / WHEEL_SEPARATION
        x, y, yaw = self.wheel_pose
        self.wheel_pose = np.array([x + ahead * np.cos(yaw + turn / 2), y + ahead * np.sin(yaw + turn / 2), yaw + turn])
        self.wheel_speed = ahead / period, turn / period

    @staticmethod
    def _odometry(stamp, x, y, yaw, speed):
        msg = Odometry(child_frame_id='base_footprint')
        msg.header.stamp, msg.header.frame_id = stamp, 'odom'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = map(float, speed)
        return msg

    @staticmethod
    def _transform(stamp, parent, child, matrix):
        msg = TransformStamped(child_frame_id=child)
        msg.header.stamp, msg.header.frame_id = stamp, parent
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = matrix[:3, 3].tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
        return msg

    def _send_odom(self, stamp, poses):
        base = poses['base_footprint']
        linear, angular = self._base_speed()
        msg = self._odometry(stamp, base[0, 3], base[1, 3], yaw_of(base), (linear[0], linear[1], angular[2]))
        self.pubs['odom'].publish(msg)
        if self.args.publish_tf:                        # flat, as Gazebo does: the robot does not know that it leans
            tf = TransformStamped(child_frame_id='base_footprint', header=msg.header)
            tf.transform.translation.x, tf.transform.translation.y = msg.pose.pose.position.x, msg.pose.pose.position.y
            tf.transform.rotation = msg.pose.pose.orientation
            self.pubs['tf'].publish(TFMessage(transforms=[tf]))

    def _send_wheel_odom(self, stamp, _):
        self.pubs['wheel_odom'].publish(self._odometry(stamp, *self.wheel_pose, (self.wheel_speed[0], 0.0, self.wheel_speed[1])))

    def _send_imu(self, stamp, poses):
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp, 'imu_link'
        q = msg.orientation
        lean = np.append(self.tilt_bias + self.tilt_rng.normal(0, TILT_NOISE, 2), 0.0)       # error of roll and pitch
        q.x, q.y, q.z, q.w = (Rotation.from_matrix(poses['base_footprint'][:3, :3]) * Rotation.from_rotvec(lean)).as_quat().tolist()
        # Mean rate since the last message, as a real gyro gives: a rate at one instant misses the jolt of a wheel that falls off an apple.
        turn = Rotation.from_matrix(poses['base_footprint'][:3, :3])
        rate = (self.last_turn.inv() * turn).as_rotvec() / (EVERY['imu'] * BLOCK / RATE)
        self.last_turn = turn
        msg.angular_velocity.x, msg.angular_velocity.y = float(rate[0]), float(rate[1])
        msg.angular_velocity.z = float(rate[2] + self.gyro_bias + self.rng.normal(0, GYRO_NOISE))
        self.pubs['imu'].publish(msg)

    def _send_gps(self, stamp, poses):
        body, offset = self.antenna
        east, north, up = (poses[body] @ offset)[:3, 3]
        msg = NavSatFix()
        msg.header.stamp, msg.header.frame_id = stamp, 'gps_link'
        msg.latitude, msg.longitude = map(float, enu_to_geodetic(east, north, *self.datum))
        msg.altitude = float(self.altitude + up)
        self.pubs['gps'].publish(msg)

    def _send_bumper(self, stamp, contacts):
        msg = Contacts()
        msg.header.stamp = stamp
        for a, b, _, place in contacts:
            if a in BUMPER or b in BUMPER:
                part, other = (a, b) if a in BUMPER else (b, a)
                contact = Contact()
                contact.collision1.name, contact.collision2.name = f'applepic::base_footprint::{part}', other
                contact.positions.append(Twist().linear)
                contact.positions[0].x, contact.positions[0].y, contact.positions[0].z = map(float, place)
                msg.contacts.append(contact)
        if msg.contacts:
            self.pubs['bumper'].publish(msg)

    def _send_poses(self, stamp, poses):
        self.pubs['poses'].publish(TFMessage(transforms=[
            self._transform(stamp, 'world', name, poses[name]) for name in ('base_footprint', *self.apples)]))

    def _paint(self, stamp, poses, tick):
        self.images.place(poses)
        shots = self.images.render(list(self.views), EVERY['images'] * BLOCK / RATE)
        for view in ('head', 'wrist'):
            shot, camera = shots[view], self.views[view]
            height, width = shot.shape[:2]
            image, info = Image(height=height, width=width, encoding='rgb8', step=3 * width), CameraInfo(height=height, width=width)
            image.header.stamp = info.header.stamp = stamp
            image.header.frame_id = info.header.frame_id = 'camera_optical_frame' if view == 'head' else 'wrist_camera_optical_frame'
            image.data = array.array('B', shot.tobytes())
            focal = width / 2 / np.tan(camera['hfov'] / 2)
            info.distortion_model, info.d = 'plumb_bob', [0.0] * 5
            info.k = [focal, 0.0, width / 2, 0.0, focal, height / 2, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [focal, 0.0, width / 2, 0.0, 0.0, focal, height / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.pubs[view][0].publish(image)
            self.pubs[view][1].publish(info)
        if 'film' in shots:
            for name, shot in (('film', shots['film']), ('film_head', shots['head'][::2, ::2]), ('film_wrist', shots['wrist'])):
                cv2.imwrite(str(self.args.out / name / f'{tick:07d}.jpg'), shot[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', default=str(ROOT / 'src/applepic_gazebo/config/orchard_real.yaml'))
    parser.add_argument('--trees', type=int, default=0, help='only the first trees of the config; 0: all')
    parser.add_argument('--bench', type=int, default=0, help='pick bench: this number of apples, waiting behind the robot, and no tree')
    parser.add_argument('--depot', action='store_true', help='with --bench: the depot, bare soil and its marks, instead of grass')
    parser.add_argument('--joint-error', type=float, default=0.0, help='rad, each joint of the arm stands that far from what its encoder says')
    parser.add_argument('--seed', type=int, help='of the apples; default: the one of the config')
    parser.add_argument('--start', type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--rtf', type=float, default=1.0, help='simulated time / real time, at most; 0: as fast as possible')
    parser.add_argument('--pad-friction', type=float, default=PAD_FRICTION, help='of the fingers on an apple; training: 0.6 to 1.3')
    parser.add_argument('--renderer', choices=('pathtracing', 'minimal'), default='pathtracing')
    parser.add_argument('--log', action='store_true', help='every pose of the run in OUT/poses.f32, for film_mission.py')
    parser.add_argument('--no-images', action='store_true')
    parser.add_argument('--publish-tf', type=lambda v: v.lower() == 'true', default=True, help='false with localization:=gps')
    parser.add_argument('--gps-seed', type=int, default=0, help='of the gyro noise')
    parser.add_argument('--tilt-bias', type=float, default=TILT_BIAS, help='deg, standard deviation of the constant error of the IMU on pitch and roll')
    parser.add_argument('--view', type=float, nargs='+', help='film camera: eye x y z, target x y z, field of view; its pictures and those of the robot in OUT/film*, named by time x 120')
    parser.add_argument('--view-follows', action='store_true', help='the film camera moves with the robot')
    parser.add_argument('--out', type=Path, default=ROOT / 'sim_newton/out/world')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = RosWorld(args)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    node.get_logger().info(f'world ready: {len(node.apples)} apples')
    begin = deadline = report = time.perf_counter()
    ticks = 0
    try:
        while rclpy.ok():
            node.advance()
            ticks += 1
            deadline = max(deadline + BLOCK / RATE / args.rtf, time.perf_counter() - 0.05) if args.rtf else 0.0
            while True:                                 # orders are taken as soon as they come, between two rounds
                left = deadline - time.perf_counter()
                executor.spin_once(timeout_sec=max(0.0, left))
                if left <= 0:
                    break
            now = time.perf_counter()
            if now - report > 30:
                node.get_logger().info(f'{ticks * BLOCK / RATE / (now - report):.2f} times real time')
                report, ticks = now, 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        simulated = node.tick * BLOCK / RATE
        (args.out / 'speed.json').write_text(json.dumps({'simulated': simulated, 'real': time.perf_counter() - begin}))
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
