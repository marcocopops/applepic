"""The orchard_config launch argument must reach every node that reads the orchard."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest

LAUNCH_DIR = os.path.join(os.path.dirname(__file__), '..', 'launch')


def _orchard_params(launch_file, **launch_args):
    """{executable: orchard_config} over a launch file and the ApplePic launch files it includes."""
    context = LaunchContext()
    context.launch_configurations.update(launch_args)
    found = {}

    def walk(entities):
        for entity in entities:
            if entity.condition and not entity.condition.evaluate(context):
                continue
            if isinstance(entity, DeclareLaunchArgument):
                entity.execute(context)
            elif isinstance(entity, OpaqueFunction):
                walk(entity.execute(context) or [])
            elif isinstance(entity, IncludeLaunchDescription):
                source = entity.launch_description_source
                description = source.get_launch_description(context)
                if 'applepic_bringup' not in source.location:
                    continue
                # Arguments are set as the include would, in a scope of their own.
                saved = dict(context.launch_configurations)
                context.launch_configurations.clear()
                for name, value in entity.launch_arguments:
                    context.launch_configurations[name] = perform_substitutions(
                        _with(context, saved), normalize_to_list_of_substitutions(value))
                walk(description.entities)
                context.launch_configurations.clear()
                context.launch_configurations.update(saved)
            elif isinstance(entity, Node):
                for params in evaluate_parameters(context, entity._Node__parameters):
                    if isinstance(params, dict) and 'orchard_config' in params:
                        found[entity.node_executable] = params['orchard_config']

    source = PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, launch_file))
    walk(source.get_launch_description(context).entities)
    return found


def _with(context, configurations):
    """Return a context holding these launch configurations."""
    other = LaunchContext()
    other.launch_configurations.update(configurations)
    return other


@pytest.mark.parametrize('simulator', ['gazebo', 'newton'])
@pytest.mark.parametrize('launch_file, nodes', [
    ('sim.launch.py', {'localizer'}),
    ('perception.launch.py', {'localizer'}),
    ('mission.launch.py', {'localizer', 'mission'}),
    ('demo.launch.py', {'localizer', 'mission', 'mission_viz'}),
])
def test_orchard_config_reaches_every_node(launch_file, nodes, simulator):
    if simulator == 'newton' and launch_file != 'mission.launch.py':
        pytest.skip('only the mission has the choice')
    default = os.path.join(get_package_share_directory('applepic_gazebo'), 'config',
                           'orchard.yaml')
    assert _orchard_params(launch_file, simulator=simulator) == dict.fromkeys(nodes, default)
    given = _orchard_params(launch_file, simulator=simulator, orchard_config='/some/where/moved.yaml')
    assert given == dict.fromkeys(nodes, '/some/where/moved.yaml')
