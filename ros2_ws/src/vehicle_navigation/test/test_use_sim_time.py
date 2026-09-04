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

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest
import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]


def _load_launch_module(name: str, relative_path: str):
    path = REPO_ROOT / relative_path
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load launch module from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _set_path(data: dict, path: str, value) -> None:
    current = data
    parts = path.split('.')
    for part in parts[:-1]:
        current = current.setdefault(part, {})
    current[parts[-1]] = value


def _get_path(data: dict, path: str):
    current = data
    for part in path.split('.'):
        current = current[part]
    return current


@pytest.fixture(scope='module')
def launch_modules():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('nav2_common.launch')
    return {
        'navigation': _load_launch_module(
            'vehicle_navigation_launch',
            'ros2_ws/src/vehicle_navigation/launch/navigation.launch.py',
        ),
        'slam': _load_launch_module(
            'vehicle_slam_launch',
            'ros2_ws/src/vehicle_localization/launch/slam.launch.py',
        ),
        'localization': _load_launch_module(
            'vehicle_localization_launch',
            'ros2_ws/src/vehicle_localization/launch/localization.launch.py',
        ),
    }


@pytest.mark.parametrize(
    ('module_name', 'rewrite_helper', 'paths'),
    [
        (
            'navigation',
            '_nav2_use_sim_time_rewrites',
            (
                'amcl.ros__parameters.use_sim_time',
                'map_server.ros__parameters.use_sim_time',
                'controller_server.ros__parameters.use_sim_time',
                'local_costmap.local_costmap.ros__parameters.use_sim_time',
                'global_costmap.global_costmap.ros__parameters.use_sim_time',
                'planner_server.ros__parameters.use_sim_time',
                'smoother_server.ros__parameters.use_sim_time',
                'behavior_server.ros__parameters.use_sim_time',
                'bt_navigator.ros__parameters.use_sim_time',
                'waypoint_follower.ros__parameters.use_sim_time',
                'velocity_smoother.ros__parameters.use_sim_time',
                'collision_monitor.ros__parameters.use_sim_time',
                'route_server.ros__parameters.use_sim_time',
                'docking_server.ros__parameters.use_sim_time',
            ),
        ),
        (
            'slam',
            '_slam_param_rewrites',
            ('slam_toolbox.ros__parameters.use_sim_time',),
        ),
        (
            'localization',
            '_localization_param_rewrites',
            (
                'map_server.ros__parameters.use_sim_time',
                'amcl.ros__parameters.use_sim_time',
            ),
        ),
    ],
)
@pytest.mark.parametrize(
    ('requested_value', 'expected_value'),
    [('false', False), ('true', True)],
)
def test_launch_time_use_sim_time_rewrite_is_typed_and_scoped(
    tmp_path,
    launch_modules,
    module_name,
    rewrite_helper,
    paths,
    requested_value,
    expected_value,
):
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration
    from nav2_common.launch import RewrittenYaml

    source = {}
    for path in paths:
        _set_path(source, path, True)
    _set_path(source, 'unrelated_node.ros__parameters.sentinel', 'keep-me')
    source_path = tmp_path / f'{module_name}-params.yaml'
    source_path.write_text(yaml.safe_dump(source), encoding='utf-8')

    context = LaunchContext()
    context.launch_configurations['use_sim_time'] = requested_value
    module = launch_modules[module_name]
    configured = RewrittenYaml(
        source_file=str(source_path),
        param_rewrites=getattr(module, rewrite_helper)(
            LaunchConfiguration('use_sim_time')
        ),
        convert_types=True,
    )

    rewritten_path = Path(configured.perform(context))
    try:
        rewritten = yaml.safe_load(rewritten_path.read_text(encoding='utf-8'))
    finally:
        rewritten_path.unlink(missing_ok=True)

    for path in paths:
        assert _get_path(rewritten, path) is expected_value
    assert _get_path(
        rewritten, 'unrelated_node.ros__parameters.sentinel'
    ) == 'keep-me'
