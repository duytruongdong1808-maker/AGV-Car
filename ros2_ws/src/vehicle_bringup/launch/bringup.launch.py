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
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _validate_mode(context, *args, **kwargs):
    del args, kwargs
    sim_value = context.perform_substitution(LaunchConfiguration('sim')).lower()
    nav2_value = context.perform_substitution(LaunchConfiguration('nav2')).lower()
    slam_value = context.perform_substitution(LaunchConfiguration('slam')).lower()
    fixed_path_value = context.perform_substitution(
        LaunchConfiguration('fixed_path', default='false')
    ).lower()
    explore_value = context.perform_substitution(LaunchConfiguration('explore')).lower()
    map_value = context.perform_substitution(LaunchConfiguration('map')).strip()
    timeout_value = context.perform_substitution(
        LaunchConfiguration('readiness_timeout')
    ).strip()

    if sim_value not in ('true', 'false'):
        raise RuntimeError("sim must be 'true' or 'false'")
    if nav2_value not in ('true', 'false'):
        raise RuntimeError("nav2 must be 'true' or 'false'")
    if slam_value not in ('true', 'false'):
        raise RuntimeError("slam must be 'true' or 'false'")
    if explore_value not in ('true', 'false'):
        raise RuntimeError("explore must be 'true' or 'false'")
    try:
        if float(timeout_value) <= 0.0:
            raise ValueError
    except ValueError as exc:
        raise RuntimeError('readiness_timeout must be a positive number') from exc

    if fixed_path_value not in ('true', 'false'):
        raise RuntimeError("fixed_path must be 'true' or 'false'")
    if fixed_path_value == 'true' and (
        sim_value != 'true' or nav2_value != 'true' or slam_value != 'true'
        or explore_value != 'false'
    ):
        raise RuntimeError('fixed_path requires simulated live SLAM and Nav2 without exploration')

    if explore_value == 'true':
        if sim_value != 'true':
            raise RuntimeError('explore:=true requires sim:=true')
        if nav2_value != 'true':
            raise RuntimeError('explore:=true requires nav2:=true')
        if slam_value != 'true':
            raise RuntimeError('explore:=true requires slam:=true mapping mode')

    if nav2_value == 'true' and slam_value == 'false':
        if not map_value:
            raise RuntimeError(
                'Localization requires map:=<map.yaml> when slam:=false. '
                'Use slam:=true for mapping or nav2:=false for drivetrain-only.'
            )
        map_path = os.path.abspath(os.path.expanduser(map_value))
        if not os.path.isfile(map_path):
            raise RuntimeError(f'Localization map YAML does not exist: {map_path}')

        image_value = None
        with open(map_path, encoding='utf-8') as map_file:
            for line in map_file:
                match = re.match(r'^\s*image\s*:\s*(.*?)\s*(?:#.*)?$', line)
                if match:
                    image_value = match.group(1).strip().strip("'\"")
                    break
        if not image_value:
            raise RuntimeError(
                f'Localization map YAML has no image entry: {map_path}'
            )
        if image_value.startswith(('package://', 'file://')):
            raise RuntimeError(
                'Localization map image must be a local relative or absolute path '
                f'(got {image_value!r}).'
            )
        image_path = os.path.abspath(
            os.path.join(os.path.dirname(map_path), image_value)
        )
        if not os.path.isfile(image_path):
            raise RuntimeError(
                f'Localization map image does not exist: {image_path}'
            )
    if nav2_value == 'false' and slam_value == 'true':
        return [
            LogInfo(
                msg='[WARNING] nav2:=false selects drivetrain-only mode; slam:=true is ignored.'
            )
        ]
    return []


def generate_launch_description():
    bringup_share = get_package_share_directory('vehicle_bringup')
    sim_share = get_package_share_directory('vehicle_simulation')
    loc_share = get_package_share_directory('vehicle_localization')
    nav_share = get_package_share_directory('vehicle_navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim = LaunchConfiguration('sim')
    slam = LaunchConfiguration('slam')
    nav2 = LaunchConfiguration('nav2')
    explore = LaunchConfiguration('explore')
    fixed_path = LaunchConfiguration('fixed_path', default='false')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    map_yaml = LaunchConfiguration('map')
    readiness_timeout = LaunchConfiguration('readiness_timeout')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    args = [
        DeclareLaunchArgument(
            'sim',
            default_value='true',
            description=(
                'Start Gazebo and simulation spawners when true. When false, '
                'the real drivetrain bridge remains a Phase 1 placeholder.'
            ),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('nav2', default_value='true'),
        DeclareLaunchArgument('fixed_path', default_value='false'),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Enable known-space planning for a supervised Auto Mapping session.',
        ),
        DeclareLaunchArgument(
            'nav_motion_model',
            default_value='default',
            choices=['default', 'Omni', 'DiffDrive'],
            description='Override the Nav2 motion model in simulation.',
        ),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(sim_share, 'worlds', 'test_world.sdf'),
            description='Gazebo world file.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Map YAML for localization when slam:=false.',
        ),
        DeclareLaunchArgument(
            'readiness_timeout',
            default_value='60.0',
            description='Seconds before startup readiness fails.',
        ),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='-1.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
    ]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'headless': headless,
            'world': world,
        }.items(),
        condition=IfCondition(sim),
    )

    real_drivetrain_placeholder = LogInfo(
        msg=(
            '[WARNING] sim:=false selected: Gazebo and simulation spawners '
            'are disabled. The real drivetrain bridge is not implemented yet; '
            'this is an intentional Phase 1 placeholder.'
        ),
        condition=UnlessCondition(sim),
    )

    mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[
            os.path.join(bringup_share, 'config', 'twist_mux.yaml'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('cmd_vel_out', '/cmd_vel')],
        output='screen',
    )

    adapter = Node(
        package='vehicle_bringup',
        executable='twist_to_stamped.py',
        name='cmd_vel_stamped_adapter',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'input_topic': '/cmd_vel',
                'output_topic': '/mecanum_drive_controller/reference',
            }
        ],
        output='screen',
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'slam.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(
            PythonExpression([
                "'",
                slam,
                "'.lower() == 'true' and '",
                nav2,
                "'.lower() == 'true'",
            ])
        ),
    )

    saved_map_preview = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'map_preview.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(
            PythonExpression([
                "'", slam, "'.lower() == 'true' and '", nav2,
                "'.lower() == 'true'",
            ])
        ),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'localization.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_yaml,
        }.items(),
        condition=IfCondition(
            PythonExpression([
                "'",
                slam,
                "'.lower() == 'false' and '",
                nav2,
                "'.lower() == 'true'",
            ])
        ),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam': slam,
            'explore': explore,
            'fixed_path': fixed_path,
            'nav_motion_model': LaunchConfiguration('nav_motion_model'),
        }.items(),
    )

    operator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('vehicle_dashboard_gateway'),
            'launch', 'dashboard_gateway.launch.py',
        )),
        launch_arguments={
            'robot_mode': 'simulation',
            'use_sim_time': use_sim_time,
            'terminal_obstacle_stop': 'true',
        }.items(),
        condition=IfCondition(fixed_path),
    )

    readiness_mode = PythonExpression(
        ["'mapping' if '", slam, "'.lower() == 'true' else 'localization'"]
    )
    readiness_gate = Node(
        package='vehicle_bringup',
        executable='readiness_gate.py',
        name='readiness_gate',
        arguments=[
            '--mode',
            readiness_mode,
            '--timeout',
            readiness_timeout,
            '--initial-pose-x',
            initial_pose_x,
            '--initial-pose-y',
            initial_pose_y,
            '--initial-pose-yaw',
            initial_pose_yaw,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(nav2),
        output='screen',
    )

    def start_navigation(event, _context):
        if event.returncode == 0:
            return [navigation]
        return [
            EmitEvent(
                event=Shutdown(
                    reason=(
                        'Readiness gate failed; Nav2 was not started '
                        f'(exit code {event.returncode}).'
                    )
                )
            )
        ]

    visualization = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(
        args
        + [
            OpaqueFunction(function=_validate_mode),
            simulation,
            real_drivetrain_placeholder,
            mux,
            adapter,
            mapping,
            saved_map_preview,
            localization,
            operator,
            readiness_gate,
            RegisterEventHandler(
                OnProcessExit(target_action=readiness_gate, on_exit=start_navigation)
            ),
            visualization,
        ]
    )
