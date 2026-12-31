"""Launch arguments shared by the launch files: localization and orchard config."""
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

LOCALIZATION_ARGS = (
    ('localization', 'truth', 'truth (ground-truth pose) or gps (GPS + wheel odometry EKF)'),
    ('gps_noise', '0.02', 'm, GPS white noise std (0.02 = RTK grade)'),
    ('gps_bias', '0.0', 'm, GPS wandering bias std'),
    ('gps_bias_tau', '60.0', 's, GPS bias correlation time'),
    ('gps_seed', '0', 'seed of the GPS error and of the gz sensor noise, < 0: random'),
)


def declare_localization_args():
    return [DeclareLaunchArgument(n, default_value=d, description=t)
            for n, d, t in LOCALIZATION_ARGS]


def localization_configs():
    """{name: LaunchConfiguration} to forward to an included launch file."""
    return {n: LaunchConfiguration(n) for n, _, _ in LOCALIZATION_ARGS}


def declare_orchard_arg():
    return DeclareLaunchArgument(
        'orchard_config', default_value='orchard.yaml',
        description='orchard YAML the world was generated from: file name in '
                    'applepic_gazebo/config or absolute path')


def orchard_config_path():
    """Path for the `orchard_config` node parameter (joining an absolute path keeps it as is)."""
    return PathJoinSubstitution(
        [FindPackageShare('applepic_gazebo'), 'config', LaunchConfiguration('orchard_config')])


def coarse_gps(noise, bias):
    """True if the error of this GPS is worth correcting on the tree trunks. RTK is better than the trunks, and a false one would only do harm."""
    return max(float(noise), float(bias)) > 0.1
