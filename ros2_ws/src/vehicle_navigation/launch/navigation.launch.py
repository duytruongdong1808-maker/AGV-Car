# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml
import yaml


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


_NAV2_USE_SIM_TIME_PATHS = (
    'amcl.ros__parameters.use_sim_time',
    'map_server.ros__parameters.use_sim_time',
    'controller_server.ros__parameters.use_sim_time',
    'local_costmap.local_costmap.ros__parameters.use_sim_time',
    'global_costmap.global_costmap.ros__parameters.use_sim_time',
    'planner_server.ros__parameters.use_sim_time',
    'smoother_server.ros__parameters.use_sim_time',
    'behavior_server.ros__parameters.use_sim_time',
    'bt_navigator.ros__parameters.use_sim_time',
    'waypoint_follower.ros__parameters.use_sim_time',
    'velocity_smoother.ros__parameters.use_sim_time',
    'collision_monitor.ros__parameters.use_sim_time',
    'route_server.ros__parameters.use_sim_time',
    'docking_server.ros__parameters.use_sim_time',
)


def _nav2_use_sim_time_rewrites(use_sim_time) -> dict:
    # Full paths are intentional: RewrittenYaml can add a missing parameter
    # only when the path identifies a concrete ros__parameters mapping. This
    # keeps the source YAML free of a misleading simulation-only default.
    return {
        path: use_sim_time for path in _NAV2_USE_SIM_TIME_PATHS
    }


def _nav2_param_rewrites(use_sim_time, footprint: str) -> dict:
    rewrites = _nav2_use_sim_time_rewrites(use_sim_time)
    rewrites.update({
        'local_costmap.local_costmap.ros__parameters.footprint': footprint,
        'global_costmap.global_costmap.ros__parameters.footprint': footprint,
    })
    return rewrites


def generate_launch_description():
    """Generate the Nav2 navigation launch description."""
    pkg_share = get_package_share_directory('vehicle_navigation')
    description_share = get_package_share_directory('vehicle_description')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')

    robot_params_path = Path(description_share) / 'config' / 'robot' / 'robot_params.yaml'
    robot_params = _load_robot_params(robot_params_path)
    footprint = _format_footprint(robot_params)
    # ROS parameter YAML has no include/import mechanism. Rewrite the two
    # costmap placeholders and inject use_sim_time into every known Nav2
    # parameter tree while preserving the caller's selected params file.
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites=_nav2_param_rewrites(use_sim_time, footprint),
        convert_types=True,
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
