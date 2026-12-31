"""ROS node: action server /pick, the learned grasping skill of the SO-101 arm.

The arm first goes above the pick zone, stops, and measures the place and the size of the apple with the wrist camera
(wrist_view.py, look.py; poses in config/look.json). From there the policy picks it, puts it in the crate and folds the arm.
An apple missed or dropped has rolled: the arm goes back above the zone and looks for it again.

The policy runs at 30 Hz and the joint targets are renewed at 120 Hz from the measured angles, as in training, both
paced by the stamps of /joint_states (simulated time). The arm ends folded even when the pick fails.
One thread only: the MultiThreadedExecutor of rclpy delivers /joint_states in bursts, with gaps up to 0.4 s.

Subscribes: /joint_states, /gripper/holding (std_msgs/Bool: both fingers touch the apple),
            /wrist_camera/image_raw, /wrist_camera/camera_info.
Publishes:  /arm_controller/commands (std_msgs/Float64MultiArray, joint targets [rad]).
Action:     /pick (applepic_interfaces/Pick).
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from applepic_interfaces.action import Pick
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64MultiArray

from applepic_skills.kinematics import Arm, quat_matrix
from applepic_skills.look import Look
from applepic_skills.pick_skill import load, PickSkill
from applepic_skills.wrist_view import apples_on_ground, nearest


class PickServer(Node):

    def __init__(self):
        super().__init__('pick_server')
        share = get_package_share_directory('applepic_skills')
        self.declare_parameter('policy', os.path.join(share, 'policies', 'pick_crate.onnx'))
        self.declare_parameter('look', True)           # false: pick at the place given by the goal
        self.declare_parameter('look_gate', 0.08)      # m, farthest from the place given by the goal
        self.declare_parameter('looks', 3)             # tries per goal, each with its own look
        self.declare_parameter('miss_time', 5.0)       # s without holding the apple before another look; usually held in 2.5 s
        self.declare_parameter('fingers_line', 325)    # px, the fingers may hide the picture below
        self.declare_parameter('robot_description', '')
        self.declare_parameter('timeout', 30.0)        # s, simulated: length of a training episode
        self.declare_parameter('fold_timeout', 10.0)   # s, more to fold the arm after a failure
        # Offset sent to each servo / offset asked by the policy: 1 for the servos of the training.
        self.declare_parameter('command_gain', [1.0] * 6)
        self.declare_parameter('record', '')           # folder: one .npz per pick, to compare with Isaac Lab
        model = self.get_parameter('policy').value
        policy, self.numbers = load(model, os.path.splitext(model)[0] + '.json')
        self.timeout, self.fold_timeout, self.record = (
            self.get_parameter(name).value for name in ('timeout', 'fold_timeout', 'record'))
        self.command_gain = np.array(self.get_parameter('command_gain').value)
        self.joints = self.numbers['joints']
        urdf = self.get_parameter('robot_description').value
        self.skill = PickSkill(Arm(urdf, self.joints), self.numbers, policy)
        self.camera = Arm(urdf, self.joints, tip='wrist_camera_optical_frame')
        self.camera_k = None
        self.look_first, self.look_gate, self.fingers, self.tries, self.miss_time = (
            self.get_parameter(name).value for name in ('look', 'look_gate', 'fingers_line', 'looks', 'miss_time'))
        with open(os.path.join(share, 'config', 'look.json'), encoding='utf-8') as f:
            self.looks = json.load(f)['looks']
        self.look = None              # movement to and from the place where the camera sees the apple
        self.seen = None              # (x, y, z, radius) measured by the wrist camera
        self.ticks_per_decision = round(self.numbers['policy_period'] / self.numbers['target_period'])
        self.holding = False
        self.goal = None              # goal being executed
        self.busy = False             # from the acceptance of a goal to its result
        self.start_time = None
        self.log, self.picks = [], 0

        self.commands = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(Bool, '/gripper/holding', self._on_holding, 10)
        self.create_subscription(CameraInfo, '/wrist_camera/camera_info', self._on_camera_info, 1)
        self.create_subscription(Image, '/wrist_camera/image_raw', self._on_image, 1)
        self.server = ActionServer(self, Pick, 'pick', self._execute, goal_callback=self._on_goal,
                                   cancel_callback=self._on_cancel)
        self.get_logger().info(f'pick server ready: {os.path.basename(model)}')

    def _on_holding(self, msg):
        self.holding = msg.data

    def _on_camera_info(self, msg):
        self.camera_k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_image(self, msg):
        time = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.look is None or self.camera_k is None or not self.look.wants(time):
            return
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :3 * msg.width]
        picture = picture.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            picture = picture[:, :, ::-1]
        origin, turn = self.camera.gripper(self.look.position)
        apples = apples_on_ground(np.ascontiguousarray(picture), self.camera_k, origin, quat_matrix(turn), self.fingers)
        self.look.add(nearest(apples, self.place, self.look_gate))

    def _reachable(self, x, y):
        (x0, x1), (y0, y1) = self.numbers['pick_zone']
        return x0 - 0.03 <= x <= x1 + 0.03 and y0 - 0.03 <= y <= y1 + 0.03

    def _on_goal(self, goal):
        point = goal.apple.point
        reason = ''
        if goal.apple.header.frame_id != 'base_footprint':
            reason = f'frame {goal.apple.header.frame_id!r} is not base_footprint'
        elif not self._reachable(point.x, point.y):
            reason = f'({point.x:.2f}, {point.y:.2f}) is outside the zone the policy was trained in'
        elif self.busy:
            reason = 'already picking'
        if reason:
            self.get_logger().warn(f'goal rejected: {reason}')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, _):
        # The goal ends once the arm is folded.
        self.canceled = True
        if self.look is not None:
            self.look.give_up('canceled')
        return CancelResponse.ACCEPT

    async def _execute(self, goal):
        point = goal.request.apple.point
        self.log, self.start_time, self.phase, self.seen, self.failure = [], None, None, None, ''
        self.goal_time, self.gave_up, self.canceled, self.looks_done = None, None, False, 0
        self.place = point.x, point.y           # where to look for the apple
        if self.look_first:
            self._start_look(goal)
        self.finished = Future()
        self.goal = goal                        # from now on, each joint state is a control tick
        duration = await self.finished
        skill = self.skill
        failure = self.failure or skill.failure
        if failure and self.canceled:
            failure = 'canceled'
        success = not failure and skill.finished
        message = failure or ('' if success else 'arm not folded in time')
        result = Pick.Result(success=success, message=message, duration=duration)
        seen = 'not seen'
        if self.seen is not None:
            result.seen.x, result.seen.y, result.seen.z = map(float, self.seen[:3])
            result.seen_diameter = float(2 * self.seen[3])
            seen = f'seen at ({self.seen[0]:.3f}, {self.seen[1]:.3f}), {200 * self.seen[3]:.1f} cm'
        self.get_logger().info(f'pick at ({point.x:.2f}, {point.y:.2f}), {seen}: '
                               f'{"done" if success else message} in {duration:.1f} s')
        if failure == 'canceled':
            goal.canceled()
        elif success:
            goal.succeed()
        else:
            goal.abort()
        self._save()
        self.busy = False
        return result

    def _start_look(self, goal, low=False):
        """`low`: from near the ground, after a miss."""
        pose = min(self.looks, key=lambda look: np.hypot(*np.subtract(look['centre'], self.place)))['pose']
        self.look, self.seen, self.phase = Look(self.numbers['stowed'], pose, low), None, None
        self.start_time = None
        self.looks_done += 1
        goal.publish_feedback(Pick.Feedback(phase='look'))
        self.gave_up = None

    def _on_joints(self, msg):
        """One control tick, when it is due."""
        if self.goal is None:
            return
        now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        index = [msg.name.index(name) for name in self.joints]
        position, velocity = np.array(msg.position)[index], np.array(msg.velocity)[index]
        if self.goal_time is None:
            self.goal_time = now
        if self.look is not None and not self._move_to_look(position, velocity, now):
            return
        if self.start_time is None:
            request = self.goal.request
            point = request.apple.point
            place, diameter = (point.x, point.y, point.z), request.diameter or 0.08
            if self.seen is not None:
                place, diameter = self.seen[:3], 2 * self.seen[3]
            self.skill.start(place, float(np.clip(diameter, *self.numbers['diameters'])) / 2, position, request.in_crate)
            self.start_time = self.next_tick = now
            self.tick = 0
        # Stamps are multiples of the physics step, so a message may come 1 ms before its tick.
        if now < self.next_tick - 0.0015:
            return
        # A late tick delays the next ones instead of being caught up in a burst.
        period = self.numbers['target_period']
        self.next_tick = max(self.next_tick + period, now + 0.5 * period)
        if self.tick % self.ticks_per_decision == 0 and self._decide(position, velocity, now):
            return
        self.tick += 1
        target = position + self.command_gain * (self.skill.target(position) - position)
        self.commands.publish(Float64MultiArray(data=target.tolist()))

    def _move_to_look(self, position, velocity, now):
        """Go above the apple, measure it, or come back folded without it. True when the policy can start."""
        look = self.look
        target = look.step(position, velocity, now)
        if look.measured is not None and self.seen is None:
            self.seen = look.measured
            self.place = self.seen[0], self.seen[1]
            if not self._reachable(*self.seen[:2]):
                look.give_up('apple out of reach')
        if look.folded:
            self.failure = look.failure
            self._end(now)
            return False
        if self.seen is not None and not look.failure:
            self.look = None
            return True
        self.commands.publish(Float64MultiArray(data=target.tolist()))
        return False

    def _end(self, now):
        self.commands.publish(Float64MultiArray(data=self.numbers['stowed']))
        self.goal = self.look = None
        self.finished.set_result(now - self.goal_time)

    def _decide(self, position, velocity, now):
        """One step of the policy. True when the pick is over."""
        elapsed = now - self.start_time
        if (self.look_first and not self.holding and not self.skill.grasped
                and (self.canceled or elapsed > self.miss_time)):
            return self._missed()
        if self.canceled or elapsed > self.timeout:
            self.skill.give_up('canceled' if self.canceled else 'timeout')
            if self.gave_up is None:             # also with the apple in the crate: the arm can jam before it is folded
                self.gave_up = now
        observation = self.skill.decide(position, velocity, self.holding)
        if self.record:
            self.log.append((now, observation, self.skill.action.copy(), self.holding))
        if self.skill.phase != self.phase:
            self.phase = self.skill.phase
            self.goal.publish_feedback(Pick.Feedback(phase=self.phase))
        if self.skill.failure and self.gave_up is None:
            self.gave_up = now
        if not self.skill.finished and (self.gave_up is None or now - self.gave_up <= self.fold_timeout):
            return False
        if (self.skill.failure == 'apple dropped' and self.skill.finished
                and self.look_first and not self.canceled and self.looks_done < self.tries):
            self._start_look(self.goal)
            return True
        self._end(now)
        return True

    def _missed(self):
        """Go up without the policy, which never learned to fold the arm from there, and look again. Always True."""
        self._start_look(self.goal, low=True)
        if self.canceled or self.looks_done > self.tries:
            self.look.give_up('apple missed')
        return True

    def _save(self):
        if self.record and self.log:
            time, obs, action, holding = (np.array(column) for column in zip(*self.log))
            np.savez_compressed(os.path.join(self.record, f'pick_{self.picks}.npz'),
                                time=time, obs=obs, action=action, holding=holding)
            self.picks += 1


def main():
    rclpy.init()
    node = PickServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
