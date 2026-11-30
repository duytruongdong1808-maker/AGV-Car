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
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class _QuotedPath(Substitution):
    def __init__(self, path):
        super().__init__()
        self.path = path

    def perform(self, context):
        return shlex.quote(context.perform_substitution(self.path))


def generate_launch_description():
    bringup_share = get_package_share_directory('vehicle_bringup')
    description_share = get_package_share_directory('vehicle_description')
    domain_id = LaunchConfiguration('ros_domain_id')
    rviz_config = LaunchConfiguration('rviz_config')
    robot_description = ParameterValue(Command([
        'xacro ',
        _QuotedPath(PathJoinSubstitution([
            description_share, 'urdf', 'vehicle.urdf.xacro',
        ])),
    ]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'ros_domain_id', default_value='42',
            description='ROS domain reserved for the offline RViz preview.',
        ),
        DeclareLaunchArgument(
            'scenario', default_value='connected_disarmed',
            description='Mock scenario: disconnected, connected_disarmed, rviz_source, '
                        'ps4_source, ps4_disconnected, lidar_running, lidar_stopped, '
                        'lidar_fault, auto, obstacle_wait, or stale.',
        ),
        DeclareLaunchArgument('goal_result', default_value='accepted'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(bringup_share, 'rviz', 'rviz_operator_preview.rviz'),
        ),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain_id),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        Node(
            package='vehicle_bringup',
            executable='rviz_operator_preview_mock.py',
            name='rviz_operator_preview_mock',
            parameters=[{
                'scenario': LaunchConfiguration('scenario'),
                'goal_result': LaunchConfiguration('goal_result'),
            }],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='offline_preview_robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_operator_preview',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
