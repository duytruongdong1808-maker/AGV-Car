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

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest


@pytest.fixture
def control_center_module():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python.packages')
    path = Path(__file__).resolve().parents[1] / 'launch' / 'runtime_control_center.launch.py'
    spec = importlib.util.spec_from_file_location('runtime_control_center_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_control_center_keeps_one_gateway_preview_server_and_rviz(control_center_module):
    root = Path(__file__).resolve().parents[4]
    shares = {
        'vehicle_bringup': root / 'ros2_ws/src/vehicle_bringup',
        'vehicle_dashboard_gateway': root / 'ros2_ws/src/vehicle_dashboard_gateway',
        'vehicle_localization': root / 'ros2_ws/src/vehicle_localization',
        'vehicle_navigation': root / 'ros2_ws/src/vehicle_navigation',
        'vehicle_simulation': root / 'ros2_ws/src/vehicle_simulation',
    }
    with patch.object(control_center_module, 'get_package_share_directory',
                      side_effect=lambda name: str(shares[name])), \
            patch.object(control_center_module, 'LaunchDescription',
                         side_effect=lambda entities: SimpleNamespace(entities=entities)), \
            patch.object(control_center_module, 'PythonLaunchDescriptionSource',
                         side_effect=lambda path: path), \
            patch.object(control_center_module, 'IncludeLaunchDescription',
                         side_effect=lambda source, **kwargs: {
                             'include': source, **kwargs,
                         }), \
            patch.object(control_center_module, 'Node', side_effect=lambda **kwargs: {
                'node': kwargs,
            }):
        description = control_center_module.generate_launch_description()

    actions = description.entities
    includes = [action for action in actions if isinstance(action, dict) and 'include' in action]
    base = next(
        action for action in includes
        if str(action['include']).endswith('bringup.launch.py')
    )
    preview = next(
        action for action in includes
        if str(action['include']).endswith('map_preview.launch.py')
    )
    gateway = next(action for action in includes
                   if str(action['include']).endswith('dashboard_gateway.launch.py'))
    base_args = dict(base['launch_arguments'])
    gateway_args = dict(gateway['launch_arguments'])

    assert base_args['sim'] == 'true'
    assert base_args['nav2'] == 'false'
    assert base_args['slam'] == 'false'
    assert base_args['rviz'] == 'false'
    assert dict(preview['launch_arguments'])['use_sim_time'] is not None
    assert gateway_args['runtime_mode_manager_enabled'] == 'true'
    assert gateway_args['runtime_topology_sim'] == 'true'
    assert gateway_args['explore_enabled'] == 'true'
    assert gateway_args['explore_auto_save_on_complete'] == 'true'
    assert gateway_args['explore_return_home_on_complete'] == 'true'
    rviz = next(action['node'] for action in actions
                if isinstance(action, dict) and action.get('node', {}).get('package') == 'rviz2')
    assert rviz['arguments'][1].endswith('vehicle_navigation/rviz/navigation.rviz')
