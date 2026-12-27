"""Demo (M8): full mission with the Gazebo GUI, RViz (orchard, trajectory, camera, HUD).

Args: headless (default false), rviz (default true), rtf (real-time factor, default 1),
plus the mission.launch.py args (world, orchard_config, x, y, yaw, capacity, loops, search_radius).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from applepic_bringup.launch_args import (
    declare_localization_args, declare_orchard_arg, localization_configs, orchard_config_path)

MISSION_ARGS = ('headless', 'world', 'orchard_config', 'x', 'y', 'yaw', 'capacity', 'loops',
                'search_radius')

# Retry until the world is up; the GUI can rarely keep up beyond ~2-3x.
SET_RTF = (
    'for i in $(seq 60); do '
    'gz service -s /world/orchard/set_physics --reqtype gz.msgs.Physics '
    '--reptype gz.msgs.Boolean --timeout 2000 '
    '--req "max_step_size: 0.001, real_time_factor: $0" 2>/dev/null | grep -q true '
    '&& echo "real-time factor set to $0" && exit 0; sleep 1; done; '
    'echo "could not set real-time factor" >&2'
)


def generate_launch_description():
    share = get_package_share_directory('applepic_bringup')
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mission.launch.py')),
        launch_arguments={**{name: LaunchConfiguration(name) for name in MISSION_ARGS},
                          **localization_configs()}.items(),
    )
    viz = Node(
        package='applepic_mission',
        executable='mission_viz',
        parameters=[{
            'use_sim_time': True,
            'orchard_config': orchard_config_path(),
            'capacity': ParameterValue(LaunchConfiguration('capacity'), value_type=int),
            'search_radius': ParameterValue(LaunchConfiguration('search_radius'),
                                            value_type=float),
        }],
        output='screen',
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(share, 'rviz', 'demo.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )
    set_rtf = ExecuteProcess(
        cmd=['bash', '-c', SET_RTF, LaunchConfiguration('rtf')],
        condition=LaunchConfigurationNotEquals('rtf', '1'),
        output='screen',
    )
    return LaunchDescription([
        *declare_localization_args(),
        declare_orchard_arg(),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rtf', default_value='1', description='simulation speed-up'),
        DeclareLaunchArgument('world', default_value='orchard.sdf',
                              description='SDF file name in applepic_gazebo/worlds or absolute path'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('capacity', default_value='10'),
        DeclareLaunchArgument('loops', default_value='1', description='0 = forever'),
        DeclareLaunchArgument('search_radius', default_value='1.9'),
        mission,
        viz,
        rviz,
        set_rtf,
    ])
