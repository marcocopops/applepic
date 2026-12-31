"""The realistic world (sim_newton/: Newton physics, OVRTX images) instead of Gazebo, with the same topics (D39, D43).

`detector:=true` adds the apple detector, `pick:=true` the /pick action, `unload:=true` the /unload action. Install sim_newton/ first (its README).
"""
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

from applepic_bringup.launch_args import coarse_gps, declare_localization_args, declare_orchard_arg, orchard_config_path


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory
    robot = xacro.process_file(os.path.join(share('applepic_description'), 'urdf', 'applepic.urdf.xacro')).toxml()
    antenna = ET.fromstring(robot).find("joint[@name='gps_joint']/origin").get('xyz').split()
    mode = value('localization').lower()
    project = os.path.abspath(os.path.join(get_package_prefix('applepic_bringup'), '..', '..', 'sim_newton'))
    # Its own Python environment, which also finds the ROS packages through PYTHONPATH.
    world = ExecuteProcess(
        cmd=[os.path.join(project, '.venv', 'bin', 'python'), '-u', '-W', 'ignore::FutureWarning', os.path.join(project, 'scripts', 'ros_world.py'),
             '--config', orchard_config_path().perform(context), '--start', value('x'), value('y'), value('yaw'), '--rtf', value('rtf'),
             '--publish-tf', str(mode == 'truth'), '--gps-seed', value('gps_seed'), *value('world_args').split()],
        name='newton_world', output='screen')
    nodes = [
        world,
        RegisterEventHandler(OnProcessExit(target_action=world, on_exit=[EmitEvent(event=Shutdown(reason='the world stopped'))])),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot, 'use_sim_time': True}]),
        Node(package='applepic_navigation', executable='localizer', output='screen',
             parameters=[{'use_sim_time': True, 'mode': mode, 'orchard_config': orchard_config_path(), 'initial_yaw': float(value('yaw')), 'use_trunks': coarse_gps(value('gps_noise'), value('gps_bias')),
                          'antenna_x': float(antenna[0]), 'antenna_y': float(antenna[1])}]),
    ]
    if mode == 'gps':
        nodes.append(Node(package='applepic_navigation', executable='gps_noise', output='screen',
                          parameters=[{'use_sim_time': True, 'stddev': float(value('gps_noise')), 'bias_stddev': float(value('gps_bias')),
                                       'bias_tau': float(value('gps_bias_tau')), 'seed': int(value('gps_seed'))}]))
    if value('detector') == 'true':
        nodes.append(Node(package='applepic_perception', executable='apple_detector', output='screen', parameters=[{'use_sim_time': True}]))
    if value('pick') == 'true':
        # The servos are those of the training, and friction holds the apple: no correction of the commands, no apple_holder.
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('applepic_skills'), 'launch', 'skills.launch.py')),
            launch_arguments={'holder': 'false', 'command_gain': str([1.0] * 6), 'record': value('record'), 'look': value('look'),
                              'timeout': value('pick_timeout')}.items()))
    if value('unload') in ('true', 'arm'):
        nodes.append(Node(package='applepic_skills', executable='unload_server', output='screen',
                          parameters=[{'robot_description': robot, 'record': value('unload_record')}]))
    return nodes


def generate_launch_description():
    arguments = (
        ('x', '0.0', ''), ('y', '0.0', ''), ('yaw', '0.0', ''),
        ('rtf', '1.0', 'simulated time / real time, at most; 0: as fast as possible'),
        ('detector', 'false', 'apple detector'), ('pick', 'false', '/pick action'), ('unload', 'false', '/unload action: true, or arm'),
        ('unload_record', '', 'folder for what /unload saw and did'),
        ('look', 'true', 'of /pick, see skills.launch.py'), ('record', '', 'of /pick, see skills.launch.py'),
        ('pick_timeout', '30.0', 'timeout of /pick, see skills.launch.py'),
        ('world_args', '', 'other options of sim_newton/scripts/ros_world.py, such as "--trees 1"'))
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text) for name, default, text in arguments),
        *declare_localization_args(), declare_orchard_arg(), OpaqueFunction(function=_setup)])
