"""Arm skills next to a running simulation (sim.launch.py): the /pick action, and the hold on the apples in Gazebo."""
import os
from typing import List

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

# A constant offset between target and angle moves a joint at a constant speed: 20 times the offset [rad/s] with the
# position servos of gz_ros2_control, (stiffness x offset - friction) / damping with those of the training. These ratios
# give the Gazebo arm the speeds of the training at the largest offset (0.91, 1.11, 1.58, 0.79, 1.14 and 0.52 rad/s).
GAZEBO_COMMAND_GAIN = [0.456, 0.696, 0.525, 0.395, 0.572, 0.867]


def generate_launch_description():
    description = get_package_share_directory('applepic_description')
    urdf = xacro.process_file(os.path.join(description, 'urdf', 'applepic.urdf.xacro')).toxml()
    # onnxruntime, put at the root of the repository by `make python-deps`: last, and for this node only.
    dependencies = os.path.join(get_package_prefix('applepic_skills'), '..', '..', '.python-deps')
    path = os.pathsep.join(filter(None, [os.environ.get('PYTHONPATH', ''), os.path.abspath(dependencies)]))
    # No use_sim_time: both nodes take the time from message stamps, and /clock comes 1000 times per second.
    return LaunchDescription([
        DeclareLaunchArgument('record', default_value='', description='folder for one .npz per pick'),
        DeclareLaunchArgument('look', default_value='true', description='false: no measurement by the wrist camera'),
        DeclareLaunchArgument('timeout', default_value='30.0', description='s, before folding the arm without the apple'),
        DeclareLaunchArgument('attach', default_value='true', description='false: friction only'),
        DeclareLaunchArgument('holder', default_value='true', description='false: not in Gazebo, the world gives /gripper/holding'),
        DeclareLaunchArgument('command_gain', default_value=str(GAZEBO_COMMAND_GAIN)),
        Node(package='applepic_skills', executable='pick_server', output='screen',
             additional_env={'PYTHONPATH': path},
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'command_gain': ParameterValue(LaunchConfiguration('command_gain'), value_type=List[float]),
                          'look': ParameterValue(LaunchConfiguration('look'), value_type=bool),
                          'timeout': ParameterValue(LaunchConfiguration('timeout'), value_type=float),
                          'record': ParameterValue(LaunchConfiguration('record'), value_type=str)}]),
        Node(package='applepic_skills', executable='apple_holder', output='screen',
             condition=IfCondition(LaunchConfiguration('holder')),
             parameters=[{'attach': ParameterValue(LaunchConfiguration('attach'), value_type=bool)}]),
    ])
