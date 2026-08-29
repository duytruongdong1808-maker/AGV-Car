import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _validate_map(context, *args, **kwargs):
    del args, kwargs
    map_path = context.perform_substitution(LaunchConfiguration('map')).strip()
    if not map_path:
        raise RuntimeError(
            'localization.launch.py requires map:=<path/to/map.yaml>'
        )
    resolved_map = os.path.abspath(os.path.expanduser(map_path))
    if not os.path.isfile(resolved_map):
        raise RuntimeError(f'Localization map YAML does not exist: {resolved_map}')
    return []


def _start_localization(context, *args, **kwargs):
    del args, kwargs
    map_path = os.path.abspath(
        os.path.expanduser(context.perform_substitution(LaunchConfiguration('map')))
    )
    params_file = context.perform_substitution(LaunchConfiguration('params_file'))
    use_sim_time = context.perform_substitution(
        LaunchConfiguration('use_sim_time')
    ).lower() == 'true'
    autostart = context.perform_substitution(
        LaunchConfiguration('autostart')
    ).lower() == 'true'
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[
                params_file,
                {
                    'yaml_filename': map_path,
                    'use_sim_time': use_sim_time,
                },
            ],
            remappings=remappings,
            output='screen',
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=remappings,
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[
                {
                    'autostart': autostart,
                    'node_names': ['map_server', 'amcl'],
                }
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('vehicle_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to a nav2_map_server YAML map.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_mecanum.yaml'),
        ),
        DeclareLaunchArgument('autostart', default_value='true'),
        OpaqueFunction(function=_validate_map),
        OpaqueFunction(function=_start_localization),
    ])
