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

import math
from pathlib import Path
import secrets

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from vehicle_lidar.footprint_filter import footprint_parameters
import yaml


def _mapping_actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    drive = IfCondition(LaunchConfiguration('drive')).evaluate(context)
    nav2 = IfCondition(LaunchConfiguration('nav2')).evaluate(context)
    mirror_scan = IfCondition(LaunchConfiguration('mirror_scan')).evaluate(context)
    if nav2 and not drive:
        raise ValueError('nav2:=true requires drive:=true')

    xyz, rpy = value('lidar_xyz').split(), value('lidar_rpy').split()
    if bool(xyz) != bool(rpy):
        raise ValueError('lidar_xyz and lidar_rpy must be provided together')
    if xyz:
        try:
            valid_mount = len(xyz) == 3 and len(rpy) == 3 and all(
                math.isfinite(float(item)) for item in xyz + rpy
            )
        except ValueError:
            valid_mount = False
        if not valid_mount:
            raise ValueError('Provide measured lidar_xyz and lidar_rpy as three numbers each')

    host = value('robot_host')
    localization = Path(get_package_share_directory('vehicle_localization'))
    gateway = Path(get_package_share_directory('vehicle_dashboard_gateway'))
    bringup = Path(get_package_share_directory('vehicle_bringup'))
    # Shared by the radar (control API) and the gateway (dashboard start/stop).
    radar_token = secrets.token_urlsafe(24)
    lidar = Path(get_package_share_directory('vehicle_lidar'))
    robot_params = lidar / 'config' / 'robot' / 'robot_params_real.yaml'
    box = footprint_parameters(str(robot_params))
    if not xyz:
        with open(robot_params, encoding='utf-8') as stream:
            params = yaml.safe_load(stream)
        xyz = [str(params['lidar_offset_x']), str(params['lidar_offset_y']),
               str(params['chassis_center_z'] + params['lidar_offset_z'])]
        rpy = ['0', '0', str(params['lidar_offset_yaw'])]
    # base_footprint and base_link share x/y, so the measured mount wins.
    box.update(lidar_x=float(xyz[0]), lidar_y=float(xyz[1]), lidar_yaw=float(rpy[2]))
    odom_parameters = {'telemetry_url': f'http://{host}/status', 'use_sim_time': False}
    if drive:
        odom_parameters['publish_odometry'] = False
    actions = [
        ExecuteProcess(
            cmd=['ros2', 'run', 'vehicle_lidar', 'radar', '--robot-host', host,
                 '--robot-port', value('robot_port')], output='screen',
            additional_env={'LIDAR_RADAR_TOKEN': radar_token},
        ),
        Node(package='vehicle_lidar', executable='scan_node', output='screen',
             parameters=[{'host': '127.0.0.1', 'port': 8769,
                          'frame_id': 'lidar_link', 'mirror_scan': mirror_scan,
                          'use_sim_time': False}],
             remappings=[('/scan', '/scan_raw')]),
        Node(package='vehicle_lidar', executable='footprint_filter', output='screen',
             parameters=[dict(box, use_sim_time=False, mirror_scan=mirror_scan)]),
        Node(package='vehicle_lidar', executable='odom_node', output='screen',
             parameters=[odom_parameters]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='measured_lidar_mount', output='screen',
             arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                        '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                        '--frame-id', 'base_footprint', '--child-frame-id', 'lidar_link'],
             parameters=[{'use_sim_time': False}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(localization / 'launch' / 'slam.launch.py')),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gateway / 'launch' / 'dashboard_gateway.launch.py')),
            condition=IfCondition(LaunchConfiguration('gateway')),
            launch_arguments={'use_sim_time': 'false', 'robot_mode': 'robot',
                              'static_directory': value('static_directory'),
                              'maps_directory': value('maps_directory'),
                              'lidar_radar_url': 'http://127.0.0.1:8768/',
                              'lidar_radar_token': radar_token}.items(),
        ),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(bringup / 'rviz' / 'robot_mapping.rviz')],
             parameters=[{'use_sim_time': False}]),
    ]
    if drive:
        actions.extend([
            Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
                 parameters=[str(bringup / 'config' / 'twist_mux.yaml'), {'use_sim_time': False}],
                 remappings=[('cmd_vel_out', '/cmd_vel')]),
            Node(package='vehicle_robot_link', executable='drive_bridge', output='screen',
                 parameters=[{'robot_host': host, 'secret_file': value('secret_file'),
                              'use_sim_time': False}]),
            Node(package='vehicle_robot_link', executable='return_home', output='screen',
                 parameters=[{'use_sim_time': False, 'nav2': nav2}]),
        ])
    if nav2:
        navigation = Path(get_package_share_directory('vehicle_navigation'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': 'false', 'real_robot': 'true',
                'robot_params_file': str(robot_params),
            }.items(),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_host', default_value='orc-k2.local'),
        DeclareLaunchArgument('robot_port', default_value='8770'),
        DeclareLaunchArgument('mirror_scan', default_value='false',
                              description='Flip scan and footprint mask across the LiDAR Y axis'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false'),
        DeclareLaunchArgument('secret_file', default_value='~/.config/orc_k2/drive_link_secret'),
        DeclareLaunchArgument('lidar_xyz', default_value='',
                              description='Override mount xyz in metres from base_footprint '
                                          '(with lidar_rpy; default: real profile)'),
        DeclareLaunchArgument('lidar_rpy', default_value='',
                              description='Override mount roll pitch yaw in radians '
                                          '(with lidar_xyz; default: real profile)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gateway', default_value='true'),
        DeclareLaunchArgument('static_directory', default_value='',
                              description='Built dashboard/dist served by the gateway'),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        OpaqueFunction(function=_mapping_actions),
    ])
