"""ROS node: action server /pick, the learned grasping skill of the SO-101 arm.

The policy runs at 30 Hz and the joint targets are renewed at 120 Hz from the measured angles, as in training, both
paced by the stamps of /joint_states (simulated time). The arm ends folded even when the pick fails.
One thread only: the MultiThreadedExecutor of rclpy delivers /joint_states in bursts, with gaps up to 0.4 s.

Subscribes: /joint_states, /gripper/holding (std_msgs/Bool: both fingers touch the apple).
Publishes:  /arm_controller/commands (std_msgs/Float64MultiArray, joint targets [rad]).
Action:     /pick (applepic_interfaces/Pick).
"""
import os

from ament_index_python.packages import get_package_share_directory
from applepic_interfaces.action import Pick
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray

from applepic_skills.kinematics import Arm
from applepic_skills.pick_skill import load, PickSkill


class PickServer(Node):

    def __init__(self):
        super().__init__('pick_server')
        policies = os.path.join(get_package_share_directory('applepic_skills'), 'policies')
        self.declare_parameter('policy', os.path.join(policies, 'pick_apple_robust.onnx'))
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
        self.skill = PickSkill(Arm(self.get_parameter('robot_description').value, self.joints), self.numbers, policy)
        self.ticks_per_decision = round(self.numbers['policy_period'] / self.numbers['target_period'])
        self.holding = False
        self.goal = None              # goal being executed
        self.busy = False             # from the acceptance of a goal to its result
        self.start_time = None
        self.log, self.picks = [], 0

        self.commands = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(Bool, '/gripper/holding', self._on_holding, 10)
        self.server = ActionServer(self, Pick, 'pick', self._execute, goal_callback=self._on_goal,
                                   cancel_callback=self._on_cancel)
        self.get_logger().info(f'pick server ready: {os.path.basename(model)}')

    def _on_holding(self, msg):
        self.holding = msg.data

    def _on_goal(self, goal):
        (x0, x1), (y0, y1) = self.numbers['pick_zone']
        point = goal.apple.point
        reason = ''
        if goal.apple.header.frame_id != 'base_footprint':
            reason = f'frame {goal.apple.header.frame_id!r} is not base_footprint'
        elif not (x0 - 0.03 <= point.x <= x1 + 0.03 and y0 - 0.03 <= point.y <= y1 + 0.03):
            reason = f'({point.x:.2f}, {point.y:.2f}) is outside the zone the policy was trained in'
        elif self.busy:
            reason = 'already picking'
        if reason:
            self.get_logger().warn(f'goal rejected: {reason}')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, _):
        if self.start_time is not None:
            self.skill.give_up('canceled')      # the goal ends once the arm is folded
        return CancelResponse.ACCEPT

    async def _execute(self, goal):
        point = goal.request.apple.point
        self.log, self.start_time, self.phase = [], None, None
        self.finished = Future()
        self.goal = goal                        # from now on, each joint state is a control tick
        duration = await self.finished
        skill = self.skill
        success = skill.finished and not skill.failure
        message = skill.failure or ('' if success else 'arm not folded in time')
        self.get_logger().info(f'pick at ({point.x:.2f}, {point.y:.2f}): '
                               f'{"done" if success else message} in {duration:.1f} s')
        if skill.failure == 'canceled':
            goal.canceled()
        elif success:
            goal.succeed()
        else:
            goal.abort()
        self._save()
        self.busy = False
        return Pick.Result(success=success, message=message, duration=duration)

    def _on_joints(self, msg):
        """One control tick, when it is due."""
        if self.goal is None:
            return
        now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        index = [msg.name.index(name) for name in self.joints]
        position, velocity = np.array(msg.position)[index], np.array(msg.velocity)[index]
        if self.start_time is None:
            request = self.goal.request
            diameter = float(np.clip(request.diameter or 0.08, *self.numbers['diameters']))
            point = request.apple.point
            self.skill.start((point.x, point.y, point.z), diameter / 2, position)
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

    def _decide(self, position, velocity, now):
        """One step of the policy. True when the pick is over."""
        elapsed = now - self.start_time
        if elapsed > self.timeout:
            self.skill.give_up('timeout')
        observation = self.skill.decide(position, velocity, self.holding)
        if self.record:
            self.log.append((now, observation, self.skill.action.copy(), self.holding))
        if self.skill.phase != self.phase:
            self.phase = self.skill.phase
            self.goal.publish_feedback(Pick.Feedback(phase=self.phase))
        if not self.skill.finished and elapsed <= self.timeout + self.fold_timeout:
            return False
        self.commands.publish(Float64MultiArray(data=self.numbers['stowed']))
        self.goal = None
        self.finished.set_result(elapsed)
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
