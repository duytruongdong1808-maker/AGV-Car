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

"""Five Nav2 servers for a single goal on the robot or in Gazebo."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def _navigation_nodes(context):
    simulated = LaunchConfiguration('mode', default='robot').perform(context) == 'simulation'
    servers = {
        'controller_server': ('nav2_controller', 'controller_server'),
        'planner_server': ('nav2_planner', 'planner_server'),
        'velocity_smoother': (
            ('nav2_velocity_smoother', 'velocity_smoother') if simulated
            else ('vehicle_navigation', 'guarded_velocity_smoother')
        ),
        'collision_monitor': (
            ('nav2_collision_monitor', 'collision_monitor') if simulated
            else ('vehicle_navigation', 'guarded_collision_monitor')
        ),
        'bt_navigator': ('nav2_bt_navigator', 'bt_navigator'),
    }
    remaps = {
        'controller_server': [('cmd_vel', 'cmd_vel_nav')],
        'velocity_smoother': [('cmd_vel', '/robot/nav2/controller_verified')],
        'bt_navigator': [('navigate_to_pose', '/robot/nav2/navigate_to_pose'),
                         ('goal_pose', '/robot/nav2/goal_pose')],
    }
    if simulated:
        # Match Nav2's stock remaps and keep the simulation mux and root goal action.
        tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        remaps = {name: list(tf_remaps) for name in servers}
        for name in ('controller_server', 'velocity_smoother'):
            remaps[name].append(('cmd_vel', 'cmd_vel_nav'))
    nodes = [
        *[
            Node(package=package, executable=executable, name=name, output='screen',
                 parameters=[LaunchConfiguration('params_file')],
                 remappings=remaps.get(name, []))
            for name, (package, executable) in servers.items()
        ],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', parameters=[{
                 'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                 'node_names': list(servers),
             }]),
    ]
    if simulated:
        return [GroupAction([
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            *nodes,
        ])]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('mode', default_value='robot', choices=['robot', 'simulation']),
        OpaqueFunction(function=_navigation_nodes),
    ])
