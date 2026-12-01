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
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


_LOCALIZATION_USE_SIM_TIME_PATHS = (
    'map_server.ros__parameters.use_sim_time',
    'amcl.ros__parameters.use_sim_time',
)


def _localization_param_rewrites(use_sim_time) -> dict:
    # Map server and AMCL are separate nodes but share the Nav2 parameter
    # source. Full paths make the launch argument a typed boolean without
    # rewriting any unrelated parameter keys.
    return {
        path: use_sim_time for path in _LOCALIZATION_USE_SIM_TIME_PATHS
    }


def _configured_params():
    return ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration('params_file'),
            param_rewrites=_localization_param_rewrites(
                LaunchConfiguration('use_sim_time')
            ),
            convert_types=True,
        ),
        allow_substs=True,
    )


def _validate_map(context, *args, **kwargs):
    del args, kwargs
    map_path = context.perform_substitution(LaunchConfiguration('map')).strip()
    if not map_path:
        raise RuntimeError(
            'localization.launch.py requires map:=<path/to/map.yaml>'
        )
    resolved_map = os.path.abspath(os.path.expanduser(map_path))
    if not os.path.isfile(resolved_map):
        raise RuntimeError(f'Localization map YAML does not exist: {resolved_map}')
    return []


def _start_localization(context, *args, **kwargs):
    del args, kwargs
    configured_params = _configured_params()
    map_path = os.path.abspath(
        os.path.expanduser(context.perform_substitution(LaunchConfiguration('map')))
    )
    autostart = context.perform_substitution(
        LaunchConfiguration('autostart')
    ).lower() == 'true'
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    use_sim_time = context.perform_substitution(
        LaunchConfiguration('use_sim_time')
    ).lower() == 'true'

    return [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[
                configured_params,
                {
                    'yaml_filename': map_path,
                },
            ],
            remappings=remappings,
            output='screen',
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[configured_params],
            remappings=remappings,
            output='screen',
        ),
        Node(
            package='vehicle_localization',
            executable='localization_guard.py',
            name='localization_guard',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[
                {
                    'autostart': autostart,
                    'node_names': ['map_server', 'amcl'],
                }
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('vehicle_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to a nav2_map_server YAML map.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_mecanum.yaml'),
        ),
        DeclareLaunchArgument('autostart', default_value='true'),
        OpaqueFunction(function=_validate_map),
        OpaqueFunction(function=_start_localization),
    ])
