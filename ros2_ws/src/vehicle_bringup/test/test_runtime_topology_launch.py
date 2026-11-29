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
from unittest.mock import patch

import pytest


@pytest.fixture
def topology_module():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python.packages')
    path = Path(__file__).resolve().parents[1] / 'launch' / 'runtime_topology.launch.py'
    spec = importlib.util.spec_from_file_location('runtime_topology_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _context(**overrides):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'mode': 'mapping', 'sim': 'true', 'use_sim_time': 'true',
        'real_robot': 'false', 'explore': 'true', 'readiness_timeout': '60.0',
        'nav_motion_model': 'Omni', 'map': '', 'initial_pose_x': '1.0',
        'initial_pose_y': '-2.0', 'initial_pose_yaw': '0.5', **overrides,
    })
    return context


def _actions(module, context):
    root = Path(__file__).resolve().parents[4]
    shares = {
        'vehicle_localization': root / 'ros2_ws/src/vehicle_localization',
        'vehicle_navigation': root / 'ros2_ws/src/vehicle_navigation',
        'vehicle_description': root / 'ros2_ws/src/vehicle_description',
    }
    with patch.object(module, 'get_package_share_directory',
                      side_effect=lambda name: str(shares[name])), \
            patch.object(module, 'PythonLaunchDescriptionSource', side_effect=lambda path: path), \
            patch.object(module, 'IncludeLaunchDescription',
                         side_effect=lambda source, **kwargs: {
                             'include': source, **kwargs,
                         }), \
            patch.object(module, 'Node', side_effect=lambda **kwargs: {
                'node': kwargs,
            }), \
            patch.object(module, 'OnProcessExit', side_effect=lambda **kwargs: kwargs), \
            patch.object(module, 'RegisterEventHandler', side_effect=lambda event: {
                'handler': event,
            }):
        return module._runtime_topology_actions(context)


def test_mapping_topology_has_one_slam_authority_and_gates_nav2(topology_module):
    actions = _actions(topology_module, _context())

    assert str(actions[0]['include']).endswith('/vehicle_localization/launch/slam.launch.py')
    gate = actions[1]['node']
    assert gate['arguments'][:2] == ['--mode', 'mapping']
    handler = actions[2]['handler']['on_exit']
    event = type('Event', (), {'returncode': 0})()
    result = handler(event, None)
    navigation = result[0]
    assert str(navigation['include']).endswith('/vehicle_navigation/launch/navigation.launch.py')
    assert dict(navigation['launch_arguments'])['slam'] == 'true'
    assert dict(navigation['launch_arguments'])['explore'] == 'true'


def test_localization_topology_uses_selected_map_and_pose(tmp_path, topology_module):
    image = tmp_path / 'saved.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\x00')
    map_path = tmp_path / 'saved.yaml'
    map_path.write_text('image: saved.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')

    actions = _actions(topology_module, _context(
        mode='localization', explore='false', map=str(map_path),
        sim='false', use_sim_time='false', real_robot='true',
    ))

    assert str(actions[0]['include']).endswith(
        '/vehicle_localization/launch/localization.launch.py',
    )
    assert dict(actions[0]['launch_arguments'])['map'] == str(map_path)
    gate = actions[1]['node']
    assert gate['arguments'] == [
        '--mode', 'real_localization', '--timeout', '60.0',
        '--initial-pose-x', '1.0', '--initial-pose-y', '-2.0',
        '--initial-pose-yaw', '0.5',
    ]
    start_navigation = actions[2]['handler']['on_exit']
    result = start_navigation(type('Event', (), {'returncode': 0})(), None)
    assert result[0]['include'] is not None
    assert result[1]['node']['executable'] == 'return_home'
    assert result[1]['node']['parameters'][0]['localization_mode'] == 'amcl'


@pytest.mark.parametrize(
    ('overrides', 'message'),
    [
        ({'mode': 'other'}, 'mode must be mapping or localization'),
        ({'mode': 'localization', 'explore': 'false'}, 'map YAML does not exist'),
        ({'mode': 'localization', 'explore': 'true'}, 'explore:=true is supported only'),
        ({'initial_pose_yaw': '4.0'}, 'yaw must be within'),
        ({'sim': 'false', 'real_robot': 'false'}, 'exactly one robot backend'),
    ],
)
def test_invalid_runtime_topology_request_is_rejected(
    topology_module, overrides, message,
):
    with pytest.raises(ValueError, match=message):
        _actions(topology_module, _context(**overrides))
