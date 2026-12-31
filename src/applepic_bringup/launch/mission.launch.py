"""Full mission: simulation + apple detector + arm skill + basket sensor + mission state machine.

`simulator:=newton`: in the realistic world (sim_newton.launch.py) instead of Gazebo; `rtf` and `world_args` are for it only.
`unload:=arm` (newton only): the arm empties the crate at the depot (/unload) and lays the apples on its area; start the robot beside it (`x:=1.85`).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from applepic_bringup.launch_args import (
    declare_localization_args, declare_orchard_arg, localization_configs, orchard_config_path)


PICK_TIMEOUT = '15.0'       # s. A pick takes 6 to 12 s; a missed apple rolls away and waiting longer is useless.


def generate_launch_description():
    newton = PythonExpression(["'", LaunchConfiguration('simulator'), "' == 'newton'"])
    realistic = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('applepic_bringup'), 'launch', 'sim_newton.launch.py')),
        condition=IfCondition(newton),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in
               ('orchard_config', 'x', 'y', 'yaw', 'rtf', 'world_args', 'record')},
            **localization_configs(), 'detector': 'true', 'pick': 'true', 'pick_timeout': PICK_TIMEOUT,
            'unload': LaunchConfiguration('unload'),        # same name in both files: an included launch file shares its arguments
            'unload_record': LaunchConfiguration('unload_record'),
        }.items(),
    )
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('applepic_bringup'), 'launch', 'perception.launch.py')),
        condition=UnlessCondition(newton),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in
               ('headless', 'world', 'orchard_config', 'x', 'y', 'yaw')},
            **localization_configs(),
        }.items(),
    )
    skills = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('applepic_skills'), 'launch', 'skills.launch.py')),
        condition=UnlessCondition(newton),
        launch_arguments={'timeout': PICK_TIMEOUT, 'record': LaunchConfiguration('record')}.items(),
    )
    basket = Node(
        package='applepic_mission',
        executable='basket',
        parameters=[{'use_sim_time': True,
                     'source': PythonExpression(["'ros' if ", newton, " else 'gz'"]),
                     'capacity': ParameterValue(LaunchConfiguration('capacity'), value_type=int)}],
        output='screen',
    )
    mission = Node(
        package='applepic_mission',
        executable='mission',
        parameters=[{
            'use_sim_time': True,
            'orchard_config': orchard_config_path(),
            'unload': LaunchConfiguration('unload'),
            'capacity': ParameterValue(LaunchConfiguration('capacity'), value_type=int),
            'loops': ParameterValue(LaunchConfiguration('loops'), value_type=int),
            'search_radius': ParameterValue(LaunchConfiguration('search_radius'),
                                            value_type=float),
            'coverage_looks': ParameterValue(LaunchConfiguration('looks'), value_type=int),
            'trajectory_csv': LaunchConfiguration('trajectory_csv'),
            'exit_when_done': ParameterValue(LaunchConfiguration('exit_when_done'),
                                             value_type=bool),
            # Only a coarse GPS has an error worth correcting on the trunks (RTK does not).
            'anchor': ParameterValue(PythonExpression(
                ["'", LaunchConfiguration('localization'), "' == 'gps' and max(",
                 LaunchConfiguration('gps_noise'), ', ', LaunchConfiguration('gps_bias'),
                 ') > 0.1']), value_type=bool),
        }],
        output='screen',
    )
    return LaunchDescription([
        *declare_localization_args(),
        declare_orchard_arg(),
        DeclareLaunchArgument('simulator', default_value='gazebo', description='gazebo or newton'),
        DeclareLaunchArgument('rtf', default_value='1.0', description='newton: simulated time / real time, at most'),
        DeclareLaunchArgument('world_args', default_value='', description='newton: options of sim_newton/scripts/ros_world.py'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('world', default_value='orchard.sdf',
                              description='SDF file name in applepic_gazebo/worlds or absolute path'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('capacity', default_value='10'),
        DeclareLaunchArgument('loops', default_value='1', description='0 = forever'),
        DeclareLaunchArgument('search_radius', default_value='1.9'),
        DeclareLaunchArgument('looks', default_value='1', description='directions from which the ground around a tree is looked at: 1 or 2'),
        DeclareLaunchArgument('trajectory_csv', default_value=''),
        DeclareLaunchArgument('exit_when_done', default_value='false'),
        DeclareLaunchArgument('record', default_value='', description='folder for one .npz per pick'),
        DeclareLaunchArgument('unload', default_value='sim', choices=['sim', 'arm'], description='who empties the crate at the depot'),
        DeclareLaunchArgument('unload_record', default_value='', description='folder for what /unload saw and did'),
        realistic,
        perception,
        skills,
        basket,
        mission,
    ])
