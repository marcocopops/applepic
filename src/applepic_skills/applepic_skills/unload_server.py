"""ROS node: action server /unload, the arm empties the crate with its own eyes and puts the apples on the ground (unload_skill.py).

The apples are found in pictures of the wrist camera (crate_view.py), the movements planned by learning/scripts/unload_arm.py, a process of its own in the
environment of `learning/`. Both run beside the control of the arm, which holds still meanwhile. Time comes from the stamps of /joint_states.

Subscribes: /joint_states, /gripper/holding (std_msgs/Bool: both fingers touch the same apple), /wrist_camera/image_raw, /wrist_camera/camera_info.
Publishes:  /arm_controller/commands (std_msgs/Float64MultiArray, joint targets [rad]), only while a goal is executed.
Action:     /unload (applepic_interfaces/Unload).
"""
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import json
import multiprocessing
import os
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from applepic_interfaces.action import Unload
import cv2
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64MultiArray

from applepic_skills import crate_view
from applepic_skills.kinematics import Arm, quat_matrix
from applepic_skills.unload_skill import Unloader, Weight

JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
FOLDED = (-1.7959, -1.2933, -1.2654, -1.1502, 0.0942, 0.0)
GRIP = (0.03, 0.0, -0.10)                 # m, middle of a held apple in the frame of the gripper


class Eyes:
    """Apples of the crate from pictures, in processes of their own."""

    crate = None

    def __init__(self, urdf, hidden, workers=1):
        self.pool = ProcessPoolExecutor(workers, multiprocessing.get_context('spawn'), Eyes._start, (urdf, hidden))

    @staticmethod
    def _start(urdf, hidden):
        cv2.setNumThreads(2)
        Eyes.crate, Eyes.tip = crate_view.Crate(urdf), Arm(urdf, JOINTS, tip='wrist_camera_optical_frame')
        Eyes.hidden = cv2.imread(hidden, 0) > 0

    @staticmethod
    def _camera(q):
        out = np.eye(4)
        out[:3, 3], turn = Eyes.tip.gripper(q)
        out[:3, :3] = quat_matrix(turn)
        return out

    @staticmethod
    def _find(shots, k, correction):
        if correction is None:
            correction = crate_view.joint_errors(Eyes.crate, [p for p, _ in shots], [q for _, q in shots], Eyes._camera, k, Eyes.hidden)
        found, _ = crate_view.find_apples(Eyes.crate, [(p, Eyes._camera(q + correction)) for p, q in shots], k, Eyes.hidden)
        return found, correction

    def find(self, shots, k, correction):
        return self.pool.submit(self._find, shots, k, correction)


class Planner:
    """learning/scripts/unload_arm.py: one JSON line per question."""

    def __init__(self, folder):
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        env |= {'CUDA_VISIBLE_DEVICES': '', 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1'}
        self.process = subprocess.Popen([os.path.join(folder, '.venv/bin/python'), 'scripts/unload_arm.py'], cwd=folder, env=env,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.thread = ThreadPoolExecutor(1)
        self.numbers = self._read('ready')

    def _read(self, key):
        for line in self.process.stdout:
            if line.startswith('{') and key in (reply := json.loads(line)):
                return reply[key]
        raise RuntimeError('the planner stopped (learning/scripts/unload_arm.py)')

    def _ask(self, request):
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        return self._read('answer')

    def ask(self, **request):
        return self.thread.submit(self._ask, request)


class UnloadServer(Node):

    def __init__(self):
        super().__init__('unload_server')
        share = get_package_share_directory('applepic_skills')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('learning', os.path.abspath(os.path.join(get_package_prefix('applepic_skills'), '..', '..', 'learning')))
        self.declare_parameter('record', '')           # folder: what the robot saw and did, one JSON line per try, and its pictures
        urdf, self.record = (self.get_parameter(n).value for n in ('robot_description', 'record'))
        with open(os.path.join(share, 'config', 'crate_look.json'), encoding='utf-8') as f:
            looks = json.load(f)['poses']
        self.eyes = Eyes(urdf, os.path.join(share, 'config', 'crate_finger.png'))
        self.planner = Planner(self.get_parameter('learning').value)
        arm = Arm(urdf, JOINTS)

        def grip(q):
            place, turn = arm.gripper(q)
            return place + quat_matrix(turn) @ GRIP
        self.skill = Unloader(Weight(self.planner.numbers), FOLDED, looks, self.planner.ask, self._see, grip)
        self.camera_k, self.holding, self.goal, self.busy = None, False, None, False
        self.count = self.shots = 0
        self.commands = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 1)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(Bool, '/gripper/holding', self._on_holding, 10)
        self.create_subscription(CameraInfo, '/wrist_camera/camera_info', self._on_camera_info, 1)
        self.create_subscription(Image, '/wrist_camera/image_raw', self._on_image, 1)
        self.server = ActionServer(self, Unload, 'unload', self._execute, goal_callback=self._on_goal, cancel_callback=self._on_cancel)
        self.get_logger().info('unload server ready')

    def _see(self, shots, correction):
        if self.record:
            for picture, _ in shots:
                cv2.imwrite(os.path.join(self.record, f'look_{self.shots:04d}.jpg'), picture)
                self.shots += 1
        return self.eyes.find(shots, self.camera_k, correction)

    def _on_holding(self, msg):
        self.holding = msg.data

    def _on_camera_info(self, msg):
        self.camera_k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_image(self, msg):
        if self.goal is None or self.skill.wanted is None or self.camera_k is None:
            return
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
        picture = picture[:, :, ::-1] if msg.encoding == 'rgb8' else picture
        self.skill.add_picture(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec, np.ascontiguousarray(picture))

    def _on_goal(self, goal):
        if self.busy or not goal.spots:
            self.get_logger().warn('goal rejected: ' + ('already unloading' if self.busy else 'no place given'))
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, _):
        self.skill.canceled = True              # after the apple in hand
        return CancelResponse.ACCEPT

    async def _execute(self, goal):
        request, skill = goal.request, self.skill
        skill.start([(p.x, p.y) for p in request.spots], [(p.x, p.y) for p in request.laid], request.in_crate, request.again)
        self.begin, self.phase, self.logged, self.finished = None, '', 0, Future()
        self.goal = goal                        # from now on, each joint state is a control step
        await self.finished
        result = Unload.Result(success=skill.message == 'crate empty', message=skill.message, moved=len(skill.used), left=skill.left,
                               dropped=skill.dropped, used=skill.used, duration=skill.now - self.begin)
        self.get_logger().info(f'{result.moved} apples put down, {result.left} left, {result.dropped} dropped: {result.message}, in {result.duration:.0f} s')
        goal.canceled() if skill.canceled else goal.succeed()
        self.busy = False
        return result

    def _on_joints(self, msg):
        if self.goal is None:
            return
        now, skill = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec, self.skill
        self.begin = now if self.begin is None else self.begin
        try:
            order = skill.step(now, [msg.position[msg.name.index(n)] for n in JOINTS], self.holding)
        except Exception as problem:            # the arm stays where it is: a person has to look
            self.get_logger().error(f'unloading stopped: {problem!r}')
            skill.message, skill.finished, order = f'stopped: {problem!r}', True, None
        if order is not None:
            self.commands.publish(Float64MultiArray(data=order.tolist()))
        if skill.phase != self.phase:
            self.phase = skill.phase
            self.goal.publish_feedback(Unload.Feedback(phase=self.phase, moved=len(skill.used)))
        for entry in skill.log[self.logged:]:
            self.logged += 1
            self.get_logger().info(f'{len(entry["seen"])} apples seen, {entry["what"]}' + (f' in {entry["seconds"]:.1f} s' if 'seconds' in entry else ''))
            if self.record:
                with open(os.path.join(self.record, 'unload.jsonl'), 'a', encoding='utf-8') as f:
                    f.write(json.dumps({'goal': self.count, **entry}) + '\n')
        if skill.finished:
            self.goal = None
            self.count += 1
            self.finished.set_result(True)

    def destroy_node(self):
        self.planner.process.kill()
        self.eyes.pool.shutdown(wait=False, cancel_futures=True)
        super().destroy_node()


def main():
    rclpy.init()
    node = UnloadServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
