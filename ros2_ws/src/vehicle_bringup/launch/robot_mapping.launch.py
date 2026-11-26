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
from vehicle_lidar.footprint_filter import footprint_parameters
import yaml


def _validate_saved_map(map_value):
    """Return an absolute map YAML path after checking its local image file."""
    if not map_value.strip():
        raise ValueError('slam:=false requires map:=<saved-map.yaml>')
    map_path = Path(map_value).expanduser().absolute()
    if not map_path.is_file():
        raise ValueError(f'localization map YAML does not exist: {map_path}')
    try:
        with map_path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read localization map YAML {map_path}: {error}') from error
    if not isinstance(data, dict):
        raise ValueError(f'localization map YAML is not a mapping: {map_path}')
    image = data.get('image')
    if not isinstance(image, str) or not image.strip():
        raise ValueError(f'localization map YAML has no image entry: {map_path}')
    if image.startswith(('package://', 'file://')):
        raise ValueError('localization map image must be a local path')
    image_path = Path(image).expanduser()
    if not image_path.is_absolute():
        image_path = map_path.parent / image_path
    if not image_path.is_file():
        raise ValueError(f'localization map image does not exist: {image_path}')
    return str(map_path)


def _mapping_actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    drive = IfCondition(LaunchConfiguration('drive')).evaluate(context)
    nav2 = IfCondition(LaunchConfiguration('nav2')).evaluate(context)
    slam = IfCondition(LaunchConfiguration('slam')).evaluate(context)
    if nav2 and not drive:
        raise ValueError('nav2:=true requires drive:=true')
    map_path = None if slam else _validate_saved_map(value('map'))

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
                          'frame_id': 'lidar_link', 'use_sim_time': False}],
             remappings=[('/scan', '/scan_raw')]),
        Node(package='vehicle_lidar', executable='footprint_filter', output='screen',
             parameters=[dict(box, use_sim_time=False)]),
        Node(package='vehicle_lidar', executable='odom_node', output='screen',
             parameters=[odom_parameters]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='measured_lidar_mount', output='screen',
             arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                        '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                        '--frame-id', 'base_footprint', '--child-frame-id', 'lidar_link'],
             parameters=[{'use_sim_time': False}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                localization / 'launch' /
                ('slam.launch.py' if slam else 'localization.launch.py')
            )),
            launch_arguments=(
                {'use_sim_time': 'false'} if slam else
                {'use_sim_time': 'false', 'map': map_path}
            ).items(),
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
             arguments=[
                 '-d',
                 str(bringup / 'rviz' /
                     ('navigation.rviz' if nav2 else 'robot_mapping.rviz')),
             ],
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
                 parameters=[{'use_sim_time': False, 'nav2': nav2,
                              'localization_mode': 'slam' if slam else 'amcl'}]),
        ])
    if nav2:
        navigation = Path(get_package_share_directory('vehicle_navigation'))
        navigation_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': 'false', 'real_robot': 'true',
                'robot_params_file': str(robot_params),
                'slam': str(slam).lower(),
            }.items(),
        )
        readiness_gate = Node(
            package='vehicle_bringup', executable='readiness_gate.py',
            name='robot_navigation_readiness_gate', output='screen',
            arguments=[
                '--mode', 'real_mapping' if slam else 'real_localization',
                '--timeout', value('readiness_timeout'),
                *([] if slam else ['--wait-for-initial-pose']),
            ],
            parameters=[{'use_sim_time': False}],
        )

        def start_navigation(event, _context):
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
        DeclareLaunchArgument('robot_host', default_value='orc-k2.local'),
        DeclareLaunchArgument('robot_port', default_value='8770'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('map', default_value='',
                              description='Saved map YAML when slam:=false'),
        DeclareLaunchArgument('readiness_timeout', default_value='60.0'),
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
