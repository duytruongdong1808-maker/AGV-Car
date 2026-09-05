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


def generate_launch_description():
    """
    Launch simulation drivetrain and teleop only: no SLAM, no Nav2.

    Kept as a separate entry point because it is what the motion acceptance
    test drives, and because it is the fastest way to check the drivetrain
    without waiting for the navigation stack to come up.
    """
    bringup_share = get_package_share_directory('vehicle_bringup')
    sim_share = get_package_share_directory('vehicle_simulation')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(sim_share, 'worlds', 'test_world.sdf'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'bringup.launch.py')
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'headless': LaunchConfiguration('headless'),
                'world': LaunchConfiguration('world'),
                'rviz': LaunchConfiguration('rviz'),
                'sim': 'true',
                'slam': 'false',
                'nav2': 'false',
            }.items(),
        ),
    ])
