"""One apple pick driven by the learned policy: what it observes, what it commands, when it is over (no ROS here).

Rebuilds on the robot the observation of the training task (`learning/applepic_learning/pick_apple/robust_mdp.py`, 55
values), its milestones and its believed apple position. Without a camera on the arm, that position is the goal until the
fingers hold the apple, then it moves with the gripper, then it falls. The numbers come from the JSON file written
next to the policy.
"""
import json

import numpy as np

from applepic_skills.kinematics import quat_conjugate, quat_matrix, quat_mul

GRAVITY = 9.81


class PickSkill:
    """Call `target` at the target rate and `decide` at the policy rate, starting with `decide`."""

    def __init__(self, arm, numbers, policy):
        """`arm`: kinematics.Arm. `numbers`: content of the JSON file. `policy`: 55 values to 6 actions."""
        self.arm, self.n, self.policy = arm, numbers, policy
        array = {key: np.array(value, float) for key, value in numbers.items() if key != 'joints'}
        self.scale, self.stowed = array['action_scale'], array['stowed']
        self.origin, self.drop = array['arm_origin'], array['drop_point']
        self.basket_low, self.basket_high = array['basket_inner']
        self.root = array['arm_quaternion']
        self.to_root = quat_matrix(self.root).T

    def start(self, apple, radius, joint_pos):
        self.radius = float(radius)
        self.apple = np.array(apple, float)      # believed centre, base_footprint
        self.floor = float(apple[2])             # height of the centre on the ground
        self.in_gripper = None                   # believed centre in the gripper frame while held
        self.fall_speed = None                   # set when the fingers let go of a lifted apple
        self.grasped = self.lifted = self.in_basket = False
        self.failure = ''
        self.grasp_count = self.stable_count = self.steps = 0
        self.action = np.zeros(6)
        self.joint_target = np.array(joint_pos, float)

    def _grip(self):
        """Centre of an apple well placed between the fingers, in the gripper frame."""
        return np.array([self.n['fixed_jaw_x'] + self.radius, 0.0, -self.n['grip_depth']])

    # Believed apple
    def _follow_apple(self, position, quaternion, holding):
        rotation = quat_matrix(quaternion)
        if holding and not self.in_basket:
            if self.in_gripper is None:
                # The first touch rolls the apple. With a finger on each side it is centred between them, and it
                # cannot be further along them than their width.
                grip = self._grip()
                offset = rotation.T @ (self.apple - position) - grip
                self.in_gripper = grip + np.array([0.0, *np.clip(offset[1:], -0.015, 0.015)])
            self.apple = position + rotation @ self.in_gripper
        elif self.in_gripper is not None:
            self.in_gripper = None
            if self.grasped:
                self.fall_speed = 0.0
            else:
                self.apple[2] = self.floor
        if self.fall_speed is not None:
            over_basket = np.all((self.apple[:2] > self.basket_low[:2]) & (self.apple[:2] < self.basket_high[:2]))
            floor = self.basket_low[2] + self.radius if over_basket else self.floor
            period = self.n['policy_period']
            self.fall_speed += GRAVITY * period
            self.apple[2] = max(self.apple[2] - self.fall_speed * period, floor)

    def _update_milestones(self, joint_pos, holding):
        off_ground = self.apple[2] > self.floor + self.n['grasp_rise']
        self.grasp_count = self.grasp_count + 1 if holding and off_ground else 0
        self.grasped |= self.grasp_count >= self.n['grasp_steps']
        self.lifted |= self.grasped and self.apple[2] > self.n['lifted_height']
        inside = np.all((self.apple > self.basket_low) & (self.apple < self.basket_high))
        self.in_basket |= bool(self.grasped and inside and not holding)
        folded = np.all(np.abs(joint_pos[:5] - self.stowed[:5]) < self.n['stowed_tolerance'])
        self.stable_count = self.stable_count + 1 if self.in_basket and folded else 0
        if self.fall_speed is not None and not self.in_basket and self.apple[2] <= self.floor:
            self.give_up('apple dropped')

    def give_up(self, reason):
        """Fold the arm: the policy does it when it believes that the apple is in the basket."""
        if self.failure or self.in_basket:
            return
        self.failure = reason
        self.grasped = self.lifted = self.in_basket = True
        self.in_gripper = self.fall_speed = None
        self.apple = np.array([self.drop[0], self.drop[1], self.basket_low[2] + self.radius])

    # What the policy sees and does
    def observation(self, joint_pos, joint_vel):
        position, quaternion, linear, angular = self.arm.gripper(joint_pos, joint_vel, self.n['gripper_com'])
        return np.concatenate((
            joint_pos, joint_vel, self.joint_target, self.action,
            self.to_root @ (position - self.origin), quat_mul(quat_conjugate(self.root), quaternion),
            self.to_root @ linear, self.to_root @ angular,
            self.to_root @ (self.apple - self.origin),
            quat_matrix(quaternion).T @ (self.apple - position) - self._grip(),
            self.to_root @ (self.drop - self.apple),
            [self.radius], self.stowed[:5] - joint_pos[:5],
            [self.grasped, self.lifted, self.in_basket])).astype(np.float32)

    def decide(self, joint_pos, joint_vel, holding):
        """One policy step. Returns the observation it used."""
        joint_pos, joint_vel = np.asarray(joint_pos, float), np.asarray(joint_vel, float)
        if self.steps:                           # the milestones of the training start after the first step
            self._follow_apple(*self.arm.gripper(joint_pos), holding)
            self._update_milestones(joint_pos, holding)
        self.steps += 1
        observation = self.observation(joint_pos, joint_vel)
        self.action = np.clip(np.asarray(self.policy(observation), float), -1.0, 1.0)
        return observation

    def target(self, joint_pos):
        """Joint targets: an offset from the measured angles, renewed several times per decision."""
        self.joint_target = np.asarray(joint_pos, float) + self.scale * self.action
        return self.joint_target

    @property
    def finished(self):
        return self.stable_count >= self.n['stable_steps']

    @property
    def phase(self):
        return 'fold' if self.in_basket else 'carry' if self.lifted else 'lift' if self.grasped else 'reach'


def load(model, numbers):
    """The policy as a function, and its numbers. One CPU thread: 0.01 ms per call."""
    import onnxruntime

    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = onnxruntime.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])
    name = session.get_inputs()[0].name
    with open(numbers, encoding='utf-8') as f:
        return (lambda observation: session.run(None, {name: observation[None]})[0][0]), json.load(f)
