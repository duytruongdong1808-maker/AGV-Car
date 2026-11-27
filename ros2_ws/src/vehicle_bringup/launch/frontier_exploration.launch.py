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

"""Launch a Gazebo Auto Mapping acceptance stack with the dashboard gateway."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Start simulation, mapping, navigation, and gateway in one launch."""
    bringup_share = Path(get_package_share_directory('vehicle_bringup'))
    simulation_share = Path(get_package_share_directory('vehicle_simulation'))
    gateway_share = Path(get_package_share_directory('vehicle_dashboard_gateway'))
    default_world = str(simulation_share / 'worlds' / 'frontier_exploration.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('readiness_timeout', default_value='120.0'),
        DeclareLaunchArgument('static_directory', default_value=''),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup_share / 'launch' / 'bringup.launch.py')),
            launch_arguments={
                'sim': 'true',
                'use_sim_time': 'true',
                'slam': 'true',
                'nav2': 'true',
                'explore': 'true',
                'headless': LaunchConfiguration('headless'),
                'rviz': LaunchConfiguration('rviz'),
                'readiness_timeout': LaunchConfiguration('readiness_timeout'),
                'world': LaunchConfiguration('world'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(gateway_share / 'launch' / 'dashboard_gateway.launch.py')
            ),
            launch_arguments={
                'robot_mode': 'simulation',
                'use_sim_time': 'true',
                'explore_enabled': 'true',
                'explore_auto_save_on_complete': 'false',
                'explore_return_home_on_complete': 'false',
                'maps_directory': LaunchConfiguration('maps_directory'),
                'static_directory': LaunchConfiguration('static_directory'),
            }.items(),
        ),
    ])
