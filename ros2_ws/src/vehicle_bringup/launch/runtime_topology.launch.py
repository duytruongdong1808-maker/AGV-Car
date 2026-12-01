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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _validate_map(path_value: str) -> str:
    path = Path(path_value).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f'localization map YAML does not exist: {path}')
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read localization map YAML {path}: {error}') from error
    if not isinstance(data, dict):
        raise ValueError(f'localization map YAML is not a mapping: {path}')
    image = data.get('image')
    if not isinstance(image, str) or not image.strip():
        raise ValueError(f'localization map YAML has no image entry: {path}')
    if image.startswith(('package://', 'file://')):
        raise ValueError('localization map image must be a local relative or absolute path')
    image_path = Path(image).expanduser()
    if not image_path.is_absolute():
        image_path = path.parent / image_path
    if not image_path.is_file():
        raise ValueError(f'localization map image does not exist: {image_path}')
    return str(path)


def _runtime_topology_actions(context):
    def value(name: str) -> str:
        return LaunchConfiguration(name).perform(context).strip()

    mode = value('mode').lower()
    if mode not in {'mapping', 'localization'}:
        raise ValueError('mode must be mapping or localization')
    sim_value = value('sim').lower()
    real_value = value('real_robot').lower()
    use_sim_time_value = value('use_sim_time').lower()
    explore_value = value('explore').lower()
    if any(flag not in {'true', 'false'} for flag in (
        sim_value, real_value, use_sim_time_value, explore_value,
    )):
        raise ValueError('sim, real_robot, use_sim_time, and explore must be true or false')
    sim = sim_value == 'true'
    real_robot = real_value == 'true'
    use_sim_time = use_sim_time_value == 'true'
    explore = explore_value == 'true'
    if sim == real_robot:
        raise ValueError('sim and real_robot must select exactly one robot backend')
    if explore and mode != 'mapping':
        raise ValueError('explore:=true is supported only in Mapping mode')

    try:
        timeout = float(value('readiness_timeout'))
        pose = tuple(float(value(name)) for name in (
            'initial_pose_x', 'initial_pose_y', 'initial_pose_yaw',
        ))
    except ValueError as error:
        raise ValueError('readiness_timeout and initial pose must be numeric') from error
    if not math.isfinite(timeout) or timeout <= 0.0:
        raise ValueError('readiness_timeout must be positive and finite')
    if not all(math.isfinite(item) for item in pose):
        raise ValueError('initial pose must contain finite map-frame values')
    if not -math.pi <= pose[2] <= math.pi:
        raise ValueError('initial pose yaw must be within [-pi, pi]')
    map_path = ''
    if mode == 'localization':
        map_path = _validate_map(value('map'))

    localization_share = Path(get_package_share_directory('vehicle_localization'))
    navigation_share = Path(get_package_share_directory('vehicle_navigation'))
    description_share = Path(get_package_share_directory('vehicle_description'))
    mode_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            localization_share / 'launch' /
            ('slam.launch.py' if mode == 'mapping' else 'localization.launch.py')
        )),
        launch_arguments=(
            {'use_sim_time': str(use_sim_time).lower()}
            if mode == 'mapping' else
            {'use_sim_time': str(use_sim_time).lower(), 'map': map_path}
        ).items(),
    )
    readiness_mode = (
        f'real_{mode}' if real_robot else mode
    )
    readiness_gate = Node(
        package='vehicle_bringup',
        executable='readiness_gate.py',
        name='runtime_topology_readiness_gate',
        output='screen',
        arguments=[
            '--mode', readiness_mode,
            '--timeout', str(timeout),
            '--initial-pose-x', str(pose[0]),
            '--initial-pose-y', str(pose[1]),
            '--initial-pose-yaw', str(pose[2]),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(navigation_share / 'launch' / 'navigation.launch.py')),
        launch_arguments={
            'use_sim_time': str(use_sim_time).lower(),
            'slam': str(mode == 'mapping').lower(),
            'explore': str(explore).lower(),
            'real_robot': str(real_robot).lower(),
            'nav_motion_model': value('nav_motion_model'),
            'robot_params_file': str(
                description_share / 'config' / 'robot' /
                ('robot_params_real.yaml' if real_robot else 'robot_params.yaml')
            ),
        }.items(),
    )
    return_home = Node(
        package='vehicle_robot_link',
        executable='return_home',
        name='return_home',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'nav2': True,
            'localization_mode': 'slam' if mode == 'mapping' else 'amcl',
        }],
    )

    def start_navigation(event, _context):
        if event.returncode == 0:
            return [navigation, *([return_home] if real_robot else [])]
        return [EmitEvent(event=Shutdown(
            reason=(
                'Runtime topology readiness gate failed; Nav2 was not started '
                f'(exit code {event.returncode}).'
            )
        ))]

    return [
        mode_launch,
        readiness_gate,
        RegisterEventHandler(OnProcessExit(
            target_action=readiness_gate,
            on_exit=start_navigation,
        )),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('real_robot', default_value='false'),
        DeclareLaunchArgument('explore', default_value='false'),
        DeclareLaunchArgument('readiness_timeout', default_value='60.0'),
        DeclareLaunchArgument('nav_motion_model', default_value='default'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        OpaqueFunction(function=_runtime_topology_actions),
    ])
