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
    timeout_value = context.perform_substitution(
        LaunchConfiguration('readiness_timeout')
    ).strip()

    if sim_value not in ('true', 'false'):
        raise RuntimeError("sim must be 'true' or 'false'")
    if nav2_value not in ('true', 'false'):
        raise RuntimeError("nav2 must be 'true' or 'false'")
    if slam_value not in ('true', 'false'):
        raise RuntimeError("slam must be 'true' or 'false'")
    try:
        if float(timeout_value) <= 0.0:
            raise ValueError
    except ValueError as exc:
        raise RuntimeError('readiness_timeout must be a positive number') from exc

    if fixed_path_value not in ('true', 'false'):
        raise RuntimeError("fixed_path must be 'true' or 'false'")
    if fixed_path_value == 'true' and (
        sim_value != 'true' or nav2_value != 'true' or slam_value != 'true'
    ):
        raise RuntimeError('fixed_path requires simulated live SLAM and Nav2')

    if nav2_value == 'true' and slam_value == 'false':
        raise RuntimeError('Nav2 requires Live SLAM; use slam:=true or nav2:=false')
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
    fixed_path = LaunchConfiguration('fixed_path', default='false')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    readiness_timeout = LaunchConfiguration('readiness_timeout')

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
            'readiness_timeout',
            default_value='60.0',
            description='Seconds before startup readiness fails.',
        ),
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

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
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

    readiness_gate = Node(
        package='vehicle_bringup',
        executable='readiness_gate.py',
        name='readiness_gate',
        arguments=[
            '--mode',
            'mapping',
            '--timeout',
            readiness_timeout,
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
            operator,
            readiness_gate,
            RegisterEventHandler(
                OnProcessExit(target_action=readiness_gate, on_exit=start_navigation)
            ),
            visualization,
        ]
    )
