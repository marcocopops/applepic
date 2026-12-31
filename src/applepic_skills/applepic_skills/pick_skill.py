"""One apple pick driven by the learned policy: what it observes, what it commands, when it is over (no ROS here).

Rebuilds on the robot the observation of the training task (`learning/applepic_learning/pick_apple/robust_mdp.py`, 55
values), its milestones and its believed apple position. The wrist camera measures that position before the policy starts;
it stays there until the fingers hold the apple, then it moves with the gripper, then it falls. The robot does not see its crate:
the place where it lets the apple go depends only on how many apples are already in it. The numbers come from the JSON file
written next to the policy.
"""
import json

import numpy as np

from applepic_skills.kinematics import quat_conjugate, quat_matrix, quat_mul

GRAVITY = 9.81
HOVER_RADIUS = 0.08      # m, from the drop place: the apple is above it
REOPEN_TIME = 0.33       # s, the jaw opens after it touches again an apple let go
HOVER_TIME = 1.0         # s, held above the drop place; a normal pick lets go within 0.45 s


class PickSkill:
    """Call `target` at the target rate and `decide` at the policy rate, starting with `decide`."""

    def __init__(self, arm, numbers, policy):
        """`arm`: kinematics.Arm. `numbers`: content of the JSON file. `policy`: 55 values to 6 actions."""
        self.arm, self.n, self.policy = arm, numbers, policy
        array = {key: np.array(value, float) for key, value in numbers.items() if key != 'joints'}
        self.scale, self.stowed = array['action_scale'], array['stowed']
        self.origin, self.drop_order = array['arm_origin'], array['drop_order']
        self.crate_origin, self.crate_low, self.crate_high = array['crate_origin'], *array['crate_inner']
        self.tilt = float(np.radians(numbers['crate_tilt_deg']))            # nose down
        self.root = array['arm_quaternion']
        self.to_root = quat_matrix(self.root).T

    def start(self, apple, radius, joint_pos, in_crate=0):
        """`apple`: centre, base_footprint. `in_crate`: number of apples already in the crate."""
        self.radius = float(radius)
        self.apple = np.array(apple, float)      # believed centre, base_footprint
        self.floor = float(apple[2])             # height of the centre on the ground
        x, y = self.drop_order[min(in_crate, len(self.drop_order) - 1)]
        self.drop = np.array([x, y, self._crate_floor(x) + self.n['drop_gap'] + self.radius])
        self.in_gripper = None                   # believed centre in the gripper frame while held
        self.fall_speed = None                   # set when the fingers let go of a lifted apple
        self.grasped = self.lifted = self.in_basket = False
        self.failure = ''
        self.grasp_count = self.stable_count = self.hover_count = self.reopen_count = self.steps = 0
        self.action = np.zeros(6)
        self.joint_target = np.array(joint_pos, float)

    def _grip(self):
        """Centre of an apple well placed between the fingers, in the gripper frame."""
        return np.array([self.n['fixed_jaw_x'] + self.radius, 0.0, -self.n['grip_depth']])

    # Crate: a box with a tilted floor, without the corner where the arm stands
    def _crate_floor(self, x):
        """Height of the floor of the crate."""
        return self.crate_origin[2] + self.crate_low[2] / np.cos(self.tilt) + np.tan(self.tilt) * (self.crate_origin[0] - x)

    def _in_crate(self, point, any_height=False):
        c, s = np.cos(self.tilt), np.sin(self.tilt)
        x, y, z = point - self.crate_origin
        local = np.array([c * x - s * z, y, s * x + c * z])
        inside = (local > self.crate_low) & (local < self.crate_high)
        notch = self.n['crate_notch']
        return bool(inside[:2].all() and (inside[2] or any_height) and not (local[0] > notch[0] and local[1] > notch[1]))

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
            over_crate = self._in_crate(self.apple, any_height=True)
            floor = self._crate_floor(self.apple[0]) + self.radius if over_crate else self.floor
            period = self.n['policy_period']
            self.fall_speed += GRAVITY * period
            self.apple[2] = max(self.apple[2] - self.fall_speed * period, floor)

    def _update_milestones(self, joint_pos, holding):
        off_ground = self.apple[2] > self.floor + self.n['grasp_rise']
        self.grasp_count = self.grasp_count + 1 if holding and off_ground else 0
        self.grasped |= self.grasp_count >= self.n['grasp_steps']
        self.lifted |= self.grasped and self.apple[2] > self.n['lifted_height']
        self.in_basket |= bool(self.grasped and self._in_crate(self.apple) and not holding)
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
        self.apple = np.array([self.drop[0], self.drop[1], self._crate_floor(self.drop[0]) + self.radius])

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
        # Closing on an apple just let go, the fingers took it out of the crate. Opened only while they touch it, the jaw closed again
        # at once, several times a second.
        self.reopen_count = round(REOPEN_TIME / self.n['policy_period']) if self.in_basket and holding else max(0, self.reopen_count - 1)
        if self._stuck_above_crate(holding) or self.reopen_count:
            self.action[5] = 1.0
        return observation

    def _stuck_above_crate(self, holding):
        """An apple held askew can stop the arm a few centimetres from the drop place, where the policy waits: open the jaw."""
        above = (holding and self.lifted and not self.in_basket and self._in_crate(self.apple, any_height=True)
                 and np.hypot(*(self.apple - self.drop)[:2]) < HOVER_RADIUS)
        self.hover_count = self.hover_count + 1 if above else 0
        return self.hover_count * self.n['policy_period'] > HOVER_TIME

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
