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
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage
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


def _exploration_clearance(robot_params, nav2_params_path):
    """Use configured footprint, both costmap paddings and Nav2 goal tolerance."""
    try:
        with Path(nav2_params_path).open(encoding='utf-8') as stream:
            nav2_params = yaml.safe_load(stream)
        local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
        global_ = nav2_params['global_costmap']['global_costmap']['ros__parameters']
        padding = max(float(local['footprint_padding']), float(global_['footprint_padding']))
        goal_tolerance = float(
            nav2_params['controller_server']['ros__parameters']
            ['general_goal_checker']['xy_goal_tolerance']
        )
        half_length = float(robot_params['footprint_half_length'])
        half_width = float(robot_params['footprint_half_width'])
    except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        message = f'cannot calculate exploration clearance from profiles: {error}'
        raise ValueError(message) from error
    if (
        not all(math.isfinite(value) for value in (
            padding, goal_tolerance, half_length, half_width,
        ))
        or padding < 0.0
        or goal_tolerance < 0.0
        or half_length <= 0.0
        or half_width <= 0.0
    ):
        raise ValueError('exploration clearance profile values must be finite and nonnegative')
    return math.hypot(half_length, half_width) + math.sqrt(2.0) * padding + goal_tolerance


def _mapping_actions(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    drive = IfCondition(LaunchConfiguration('drive')).evaluate(context)
    nav2 = IfCondition(LaunchConfiguration('nav2')).evaluate(context)
    mirror_scan = IfCondition(LaunchConfiguration('mirror_scan')).evaluate(context)
    mirror_scan_left_right = IfCondition(
        LaunchConfiguration('mirror_scan_left_right')).evaluate(context)
    slam = IfCondition(LaunchConfiguration('slam')).evaluate(context)
    explore = IfCondition(LaunchConfiguration('explore')).evaluate(context)
    gateway_enabled = IfCondition(LaunchConfiguration('gateway')).evaluate(context)
    runtime_mode_manager = IfCondition(
        LaunchConfiguration('runtime_mode_manager')
    ).evaluate(context)
    if runtime_mode_manager and not drive:
        raise ValueError('runtime_mode_manager:=true requires drive:=true')
    if runtime_mode_manager and not gateway_enabled:
        raise ValueError('runtime_mode_manager:=true requires gateway:=true')
    if runtime_mode_manager and nav2:
        raise ValueError('runtime_mode_manager:=true requires nav2:=false in the persistent base')
    if explore:
        if not nav2 and not runtime_mode_manager:
            raise ValueError('explore:=true requires nav2:=true')
        if not drive:
            raise ValueError('explore:=true requires drive:=true')
        if not gateway_enabled:
            raise ValueError('explore:=true requires gateway:=true')
        if not slam and not runtime_mode_manager:
            raise ValueError('explore:=true requires slam:=true mapping mode')
    if nav2 and not drive:
        raise ValueError('nav2:=true requires drive:=true')
    map_path = None if slam or runtime_mode_manager else _validate_saved_map(value('map'))
    readiness_timeout = value('runtime_topology_readiness_timeout').strip()
    try:
        if not math.isfinite(float(readiness_timeout)) or float(readiness_timeout) <= 0.0:
            raise ValueError
    except ValueError as exc:
        raise ValueError('runtime_topology_readiness_timeout must be positive and finite') from exc
    nav_motion_model = value('runtime_topology_nav_motion_model').strip()
    if nav_motion_model not in {'default', 'Omni', 'DiffDrive'}:
        raise ValueError('runtime_topology_nav_motion_model is unsupported')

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
    exploration_clearance = str(
        _exploration_clearance(profile, navigation / 'config' / 'nav2_mecanum.yaml')
    )
    telemetry_url = value('telemetry_url').strip()
    odom_parameters = {'telemetry_url': telemetry_url or f'http://{host}/status',
                       'use_sim_time': False}
    if drive:
        odom_parameters['publish_odometry'] = bool(telemetry_url)
    rviz_config = (
        navigation / 'rviz' / 'navigation.rviz' if nav2
        or runtime_mode_manager
        else bringup / 'rviz' / 'robot_mapping.rviz'
    )
    actions = [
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
        Node(package='vehicle_lidar', executable='footprint_filter', output='screen',
             parameters=[dict(box, use_sim_time=False, mirror_scan=mirror_scan,
                              mirror_scan_left_right=mirror_scan_left_right)]),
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
                {'use_sim_time': 'false'} if slam or runtime_mode_manager else
                {'use_sim_time': 'false', 'map': map_path}
            ).items(),
            condition=UnlessCondition(LaunchConfiguration('runtime_mode_manager')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                localization / 'launch' / 'map_preview.launch.py'
            )),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('runtime_mode_manager'),
                "'.lower() == 'true' or '", LaunchConfiguration('slam'),
                "'.lower() == 'true'",
            ])),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gateway / 'launch' / 'dashboard_gateway.launch.py')),
            condition=IfCondition(LaunchConfiguration('gateway')),
            launch_arguments={'use_sim_time': 'false', 'robot_mode': 'robot',
                              'terminal_obstacle_stop': 'true',
                              'static_directory': value('static_directory'),
                              'maps_directory': value('maps_directory'),
                              'explore_enabled': str(explore).lower(),
                              'runtime_mode_manager_enabled': str(runtime_mode_manager).lower(),
                              'runtime_topology_sim': 'false',
                              'runtime_topology_use_sim_time': 'false',
                              'runtime_topology_readiness_timeout': readiness_timeout,
                              'runtime_topology_nav_motion_model': nav_motion_model,
                              'explore_auto_save_on_complete': value(
                                  'explore_auto_save_on_complete'
                              ),
                              'explore_return_home_on_complete': value(
                                  'explore_return_home_on_complete'
                              ),
                              'explore_behavior_tree': str(
                                  navigation / 'config' / 'exploration_nav.xml'
                              ),
                              'explore_clearance_m': exploration_clearance,
                              'robot_params_file': str(robot_params),
                              'lidar_radar_url': 'http://127.0.0.1:8768/',
                              'lidar_radar_token': radar_token}.items(),
        ),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(rviz_config)],
             parameters=[{'use_sim_time': False}]),
    ]
    if drive:
        actions.extend([
            Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
                 parameters=[str(bringup / 'config' / 'twist_mux.yaml'), {'use_sim_time': False}],
                 remappings=[('cmd_vel_out', '/cmd_vel')]),
            Node(package='vehicle_robot_link', executable='drive_bridge', output='screen',
                 parameters=[{'robot_host': host, 'secret_file': value('secret_file'),
                              'publish_odometry': not telemetry_url, 'use_sim_time': False}]),
            Node(package='vehicle_robot_link', executable='nav_supervisor', output='screen',
                 condition=UnlessCondition(LaunchConfiguration('runtime_mode_manager')),
                 parameters=[{'use_sim_time': False, 'nav2': nav2,
                              'localization_mode': 'slam' if slam else 'amcl'}]),
        ])
    if nav2:
        navigation_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': 'false', 'real_robot': 'true',
                'robot_params_file': str(robot_params),
                'slam': str(slam).lower(),
                'explore': str(explore).lower(),
                'fixed_path': str(slam and not explore).lower(),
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
        DeclareLaunchArgument('mirror_scan', default_value='false',
                              description='Flip scan across the LiDAR Y axis'),
        DeclareLaunchArgument('mirror_scan_left_right', default_value='false',
                              description='Flip scan across the LiDAR X axis'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false'),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Enable supervised frontier exploration in SLAM mode.',
        ),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('map', default_value='',
                              description='Saved map YAML when slam:=false'),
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
        DeclareLaunchArgument('static_directory', default_value='',
                              description='Built dashboard/dist served by the gateway'),
        DeclareLaunchArgument('maps_directory', default_value='~/maps'),
        DeclareLaunchArgument('runtime_mode_manager', default_value='false'),
        DeclareLaunchArgument('runtime_topology_readiness_timeout', default_value='60.0'),
        DeclareLaunchArgument('runtime_topology_nav_motion_model', default_value='default'),
        DeclareLaunchArgument(
            'explore_auto_save_on_complete', default_value='false',
            description='Save a map and SLAM pose graph after exploration completes.',
        ),
        DeclareLaunchArgument(
            'explore_return_home_on_complete', default_value='false',
            description='Return Home after checking a known-safe Nav2 path on completion.',
        ),
        OpaqueFunction(function=_mapping_actions),
    ])
