import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def _load_robot_params(path: Path) -> dict[str, float]:
    params = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(params, dict):
        raise ValueError(f'{path} must contain a flat robot parameter mapping')
    return params


def _format_footprint(params: dict[str, float]) -> str:
    half_length = params['footprint_half_length']
    half_width = params['footprint_half_width']
    return (
        f'[[{half_length}, {half_width}], '
        f'[{half_length}, {-half_width}], '
        f'[{-half_length}, {-half_width}], '
        f'[{-half_length}, {half_width}]]'
    )


def generate_launch_description():
    pkg_share = get_package_share_directory('vehicle_navigation')
    description_share = get_package_share_directory('vehicle_description')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')

    robot_params_path = Path(description_share) / 'config' / 'robot' / 'robot_params.yaml'
    robot_params = _load_robot_params(robot_params_path)
    footprint = _format_footprint(robot_params)
    # ROS parameter YAML has no include/import mechanism, so rewrite the two
    # costmap placeholders while preserving the caller's selected params file.
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={'footprint': footprint},
        convert_types=False,
    )

    # navigation_launch.py, not bringup_launch.py: the latter also starts
    # map_server and amcl, and amcl would fight slam_toolbox for map -> odom.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': autostart,
            # non-composed is easier to debug, and this robot is small enough
            # that the extra processes cost nothing
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_mecanum.yaml'),
        ),
        DeclareLaunchArgument('autostart', default_value='true'),
        nav2,
    ])
