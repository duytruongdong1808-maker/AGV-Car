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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('vehicle_bringup')
    localization_share = get_package_share_directory('vehicle_localization')
    navigation_share = get_package_share_directory('vehicle_navigation')
    simulation_share = get_package_share_directory('vehicle_simulation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    readiness_timeout = LaunchConfiguration('readiness_timeout')
    maps_directory = LaunchConfiguration('maps_directory')
    static_directory = LaunchConfiguration('static_directory')
    nav_motion_model = LaunchConfiguration('nav_motion_model')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={
            'sim': 'true',
            'use_sim_time': use_sim_time,
            'slam': 'false',
            'nav2': 'false',
            'rviz': 'false',
            'headless': headless,
            'world': world,
        }.items(),
    )
    preview = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(localization_share, 'launch', 'map_preview.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )
    gateway = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('vehicle_dashboard_gateway'),
                'launch', 'dashboard_gateway.launch.py',
            )
        ),
        launch_arguments={
            'robot_mode': 'simulation',
            'use_sim_time': use_sim_time,
            'static_directory': static_directory,
            'maps_directory': maps_directory,
            'explore_enabled': 'true',
            'explore_auto_save_on_complete': 'true',
            'explore_return_home_on_complete': 'true',
            'runtime_mode_manager_enabled': 'true',
            'runtime_topology_sim': 'true',
            'runtime_topology_use_sim_time': use_sim_time,
            'runtime_topology_readiness_timeout': readiness_timeout,
            'runtime_topology_nav_motion_model': nav_motion_model,
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='runtime_control_center_rviz',
        arguments=['-d', os.path.join(navigation_share, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('readiness_timeout', default_value='60.0'),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        DeclareLaunchArgument('static_directory', default_value=''),
        DeclareLaunchArgument('nav_motion_model', default_value='default'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(simulation_share, 'worlds', 'test_world.sdf'),
        ),
        DeclareLaunchArgument('headless', default_value='false'),
        base,
        preview,
        gateway,
        rviz,
    ])
