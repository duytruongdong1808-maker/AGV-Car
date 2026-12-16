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
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage
from vehicle_lidar.footprint_filter import footprint_parameters
import yaml


def _mapping_actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    transport = value('transport')
    if transport not in {'wifi', 'usb_only'}:
        raise ValueError("transport must be 'wifi' or 'usb_only'")
    drive = IfCondition(LaunchConfiguration('drive')).evaluate(context)
    nav2 = IfCondition(LaunchConfiguration('nav2')).evaluate(context)
    mirror_scan = IfCondition(LaunchConfiguration('mirror_scan')).evaluate(context)
    mirror_scan_left_right = IfCondition(
        LaunchConfiguration('mirror_scan_left_right')).evaluate(context)
    if not IfCondition(LaunchConfiguration('slam')).evaluate(context):
        raise ValueError('The real Nav Goal profile requires live SLAM')
    if nav2 and not drive:
        raise ValueError('nav2:=true requires drive:=true')
    if drive and not IfCondition(LaunchConfiguration('gateway')).evaluate(context):
        raise ValueError('drive:=true requires the operator gateway')
    if transport == 'usb_only':
        if not drive or not nav2:
            raise ValueError('transport:=usb_only requires drive:=true and nav2:=true')
        if value('telemetry_url').strip():
            raise ValueError('USB-only transport cannot use HTTP telemetry odometry')
        socket_path = Path(value('usb_socket_path'))
        if (not socket_path.is_absolute() or '..' in socket_path.parts
                or socket_path.parent != Path('/tmp/agv')
                or socket_path.suffix != '.sock'):
            raise ValueError('usb_socket_path must be a .sock file directly under /tmp/agv')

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

    # Never construct a WiFi hostname, radar process or HTTP URL for the USB profile.
    host = value('robot_host') if transport == 'wifi' else '127.0.0.1'
    localization = Path(get_package_share_directory('vehicle_localization'))
    gateway = Path(get_package_share_directory('vehicle_dashboard_gateway'))
    bringup = Path(get_package_share_directory('vehicle_bringup'))
    # Shared by the radar (control API) and the gateway (operator LiDAR service).
    radar_token = secrets.token_urlsafe(24) if transport == 'wifi' else None
    lidar = Path(get_package_share_directory('vehicle_lidar'))
    robot_params = lidar / 'config' / 'robot' / 'robot_params_real.yaml'
    with robot_params.open(encoding='utf-8') as stream:
        profile = yaml.safe_load(stream)
    box = footprint_parameters(str(robot_params))
    if not xyz:
        xyz = [str(profile['lidar_offset_x']), str(profile['lidar_offset_y']),
               str(profile['chassis_center_z'] + profile['lidar_offset_z'])]
        rpy = ['0', '0', str(profile['lidar_offset_yaw'])]
    # base_footprint and base_link share x/y, so the measured mount wins.
    box.update(lidar_x=float(xyz[0]), lidar_y=float(xyz[1]), lidar_yaw=float(rpy[2]))
    navigation = Path(get_package_share_directory('vehicle_navigation'))
    telemetry_url = value('telemetry_url').strip()
    odom_parameters = None
    if transport == 'wifi':
        odom_parameters = {'telemetry_url': telemetry_url or f'http://{host}/status',
                           'use_sim_time': False}
        if drive:
            odom_parameters['publish_odometry'] = bool(telemetry_url)
    rviz_config = (
        navigation / 'rviz' / 'navigation.rviz' if nav2
        else bringup / 'rviz' / 'robot_mapping.rviz'
    )
    actions = []
    if transport == 'wifi':
        actions.extend([
            ExecuteProcess(
                cmd=[ExecutableInPackage(package='vehicle_lidar', executable='radar'),
                     '--robot-host', host, '--robot-port', value('robot_port')], output='screen',
                sigterm_timeout='12',
                additional_env={'LIDAR_RADAR_TOKEN': radar_token},
            ),
            Node(package='vehicle_lidar', executable='scan_node', output='screen',
                 parameters=[{'host': '127.0.0.1', 'port': 8769,
                              'frame_id': 'lidar_link', 'mirror_scan': mirror_scan,
                              'mirror_scan_left_right': mirror_scan_left_right,
                              'use_sim_time': False}],
                 remappings=[('/scan', '/scan_raw')]),
            Node(package='vehicle_lidar', executable='odom_node', output='screen',
                 parameters=[odom_parameters]),
        ])
    actions.extend([
        Node(package='vehicle_lidar', executable='footprint_filter', output='screen',
             parameters=[dict(box, use_sim_time=False, mirror_scan=mirror_scan,
                              mirror_scan_left_right=mirror_scan_left_right)]),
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
            launch_arguments=({
                'use_sim_time': 'false', 'robot_mode': 'robot', 'transport': transport,
                'lidar_radar_url': 'http://127.0.0.1:8768/',
                'lidar_radar_token': radar_token,
            } if transport == 'wifi' else {
                'use_sim_time': 'false', 'robot_mode': 'robot', 'transport': transport,
                'observe_only': value('observe_only'),
            }).items(),
        ),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(rviz_config)],
             parameters=[{'use_sim_time': False}]),
    ])
    if drive and not nav2:
        actions.append(Node(
            package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
            parameters=[str(bringup / 'config' / 'twist_mux.yaml'), {'use_sim_time': False}],
            remappings=[('cmd_vel_out', '/cmd_vel')],
        ))
    if drive:
        bridge_parameters = {
            'secret_file': value('secret_file'),
            'transport': 'udp' if transport == 'wifi' else 'usb_only',
            'single_goal': nav2,
            'publish_odometry': not telemetry_url,
            'use_sim_time': False,
        }
        if transport == 'wifi':
            bridge_parameters['robot_host'] = host
        else:
            bridge_parameters.update({
                'usb_socket_path': str(socket_path),
                'observe_only': IfCondition(LaunchConfiguration('observe_only')).evaluate(context),
                'mirror_scan': mirror_scan,
                'mirror_scan_left_right': mirror_scan_left_right,
            })
        actions.extend([
            Node(package='vehicle_robot_link', executable='drive_bridge', output='screen',
                 parameters=[bridge_parameters]),
            Node(package='vehicle_robot_link', executable='nav_supervisor', output='screen',
                 parameters=[{'use_sim_time': False, 'nav2': nav2}]),
        ])
    if nav2:
        navigation_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': 'false', 'real_robot': 'true',
                'robot_params_file': str(robot_params),
                'fixed_path': 'true',
            }.items(),
        )
        readiness_gate = Node(
            package='vehicle_bringup', executable='readiness_gate.py',
            name='robot_navigation_readiness_gate', output='screen',
            arguments=[
                '--mode', 'real_mapping', '--timeout', value('readiness_timeout'),
            ],
            parameters=[{'use_sim_time': False}],
        )

        def start_navigation(event, context):
            if context.is_shutdown:
                return []
            if event.returncode == 0:
                return [navigation_action]
            return [EmitEvent(event=Shutdown(
                reason='Real robot readiness gate failed; Nav2 was not started '
                f'(exit code {event.returncode}).'
            ))]

        actions.extend([
            readiness_gate,
            RegisterEventHandler(OnProcessExit(
                target_action=readiness_gate,
                on_exit=start_navigation,
            )),
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('transport', default_value='wifi',
                              description='wifi or isolated single-USB transport'),
        DeclareLaunchArgument('usb_socket_path', default_value='/tmp/agv/full-usb.sock'),
        DeclareLaunchArgument('observe_only', default_value='true',
                              description='Start USB with motion disabled'),
        DeclareLaunchArgument('robot_host', default_value='orc-k2.local'),
        DeclareLaunchArgument('robot_port', default_value='8770'),
        DeclareLaunchArgument('mirror_scan', default_value='false',
                              description='Flip scan across the LiDAR Y axis'),
        DeclareLaunchArgument('mirror_scan_left_right', default_value='false',
                              description='Flip scan across the LiDAR X axis'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('readiness_timeout', default_value='0',
                              description='Nav2 readiness timeout; 0 waits indefinitely'),
        DeclareLaunchArgument('telemetry_url', default_value='',
                              description='HTTP odometry source, e.g. http://ROBOT_IP/status'),
        DeclareLaunchArgument('secret_file', default_value='~/.config/orc_k2/drive_link_secret'),
        DeclareLaunchArgument('lidar_xyz', default_value='',
                              description='Override mount xyz in metres from base_footprint '
                                          '(with lidar_rpy; default: real profile)'),
        DeclareLaunchArgument('lidar_rpy', default_value='',
                              description='Override mount roll pitch yaw in radians '
                                          '(with lidar_xyz; default: real profile)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gateway', default_value='true'),
        OpaqueFunction(function=_mapping_actions),
    ])
