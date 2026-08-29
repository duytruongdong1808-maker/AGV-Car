import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _validate_map(context, *args, **kwargs):
    del args, kwargs
    map_path = context.perform_substitution(LaunchConfiguration('map')).strip()
    if not map_path:
        raise RuntimeError(
            'localization.launch.py requires map:=<path/to/map.yaml>'
        )
    if not os.path.isfile(os.path.abspath(os.path.expanduser(map_path))):
        raise RuntimeError(f'Localization map YAML does not exist: {map_path}')
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory('vehicle_navigation')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_share, 'launch', 'localization_launch.py')
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'autostart': LaunchConfiguration('autostart'),
                'use_composition': 'False',
            }.items(),
        ),
    ])
