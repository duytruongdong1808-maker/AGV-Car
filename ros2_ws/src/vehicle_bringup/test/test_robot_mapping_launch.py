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
def mapping_module():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python.packages')
    path = Path(__file__).resolve().parents[1] / 'launch' / 'robot_mapping.launch.py'
    spec = importlib.util.spec_from_file_location('robot_mapping_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _context(**overrides):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({
        'robot_host': '10.0.0.5', 'robot_port': '8770',
        'lidar_xyz': '0.1 0.2 0.3', 'lidar_rpy': '0 0 0',
        'rviz': 'true', 'gateway': 'true', 'static_directory': '',
        'maps_directory': '~/maps', 'drive': 'false', 'nav2': 'false',
        'secret_file': '~/.config/orc_k2/drive_link_secret', **overrides,
    })
    return context


FOOTPRINT = {
    'lidar_x': 9.0, 'lidar_y': 9.0, 'lidar_yaw': 0.0,
    'half_length': 0.293, 'half_width': 0.181,
}


def _actions(module, context):
    def include(*args, **kwargs):
        return ('include', kwargs)

    with patch.object(module, 'Node', side_effect=lambda **kw: ('node', kw)), \
            patch.object(module, 'ExecuteProcess', side_effect=lambda **kw: ('process', kw)), \
            patch.object(module, 'IncludeLaunchDescription', side_effect=include), \
            patch.object(module, 'get_package_share_directory', return_value='/share'), \
            patch.object(module, 'footprint_parameters', return_value=dict(FOOTPRINT)):
        return module._mapping_actions(context)


def test_robot_mapping_uses_wall_clock(mapping_module):
    actions = _actions(mapping_module, _context())
    nodes = [args for kind, args in actions if kind == 'node']
    assert nodes
    assert all(node['parameters'][0]['use_sim_time'] is False for node in nodes)
    includes = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include']
    assert len(includes) == 2
    assert all(args['use_sim_time'] == 'false' for args in includes)


def test_robot_mapping_wires_scan_and_odom_to_robot_host(mapping_module):
    actions = _actions(mapping_module, _context())
    process = next(args for kind, args in actions if kind == 'process')
    assert process['cmd'][-4:] == ['--robot-host', '10.0.0.5', '--robot-port', '8770']
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['odom_node']['parameters'] == [{
        'telemetry_url': 'http://10.0.0.5/status', 'use_sim_time': False,
    }]
    assert 'twist_mux' not in nodes
    assert 'drive_bridge' not in nodes
    assert 'return_home' not in nodes
    scan = nodes['scan_node']['parameters'][0]
    assert (scan['host'], scan['port'], scan['frame_id']) == ('127.0.0.1', 8769, 'lidar_link')


def test_drive_mode_gives_bridge_sole_odometry_authority(mapping_module):
    """Wire the wall-time mux and both bridge arguments in real drive mode."""
    actions = _actions(mapping_module, _context(drive='true', secret_file='/data/secret'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['odom_node']['parameters'][0]['publish_odometry'] is False
    assert nodes['drive_bridge']['package'] == 'vehicle_robot_link'
    assert nodes['drive_bridge']['parameters'] == [{
        'robot_host': '10.0.0.5', 'secret_file': '/data/secret', 'use_sim_time': False,
    }]
    assert nodes['return_home']['parameters'] == [{'use_sim_time': False, 'nav2': False}]
    mux = nodes['twist_mux']
    assert Path(mux['parameters'][0]) == Path('/share/config/twist_mux.yaml')
    assert mux['parameters'][1] == {'use_sim_time': False}
    assert mux['remappings'] == [('cmd_vel_out', '/cmd_vel')]


def test_nav2_requires_drive(mapping_module):
    with pytest.raises(ValueError, match='nav2:=true requires drive:=true'):
        _actions(mapping_module, _context(nav2='true'))


def test_nav2_uses_real_robot_profile_on_wall_time(mapping_module):
    actions = _actions(mapping_module, _context(drive='true', nav2='true'))
    includes = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include']
    assert includes[-1] == {
        'use_sim_time': 'false', 'real_robot': 'true',
        'robot_params_file': str(Path('/share/config/robot/robot_params_real.yaml')),
    }
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['return_home']['parameters'] == [{'use_sim_time': False, 'nav2': True}]


def test_robot_mapping_filters_footprint_before_slam(mapping_module):
    actions = _actions(mapping_module, _context(lidar_rpy='0 0 1.5'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['scan_node']['remappings'] == [('/scan', '/scan_raw')]
    box = nodes['footprint_filter']['parameters'][0]
    assert (box['lidar_x'], box['lidar_y'], box['lidar_yaw']) == (0.1, 0.2, 1.5)
    assert (box['half_length'], box['half_width']) == (0.293, 0.181)


def test_robot_mapping_requires_measured_mount(mapping_module):
    with pytest.raises(ValueError, match='lidar_xyz'):
        _actions(mapping_module, _context(lidar_xyz=''))


def test_robot_mapping_forwards_dashboard_build_to_gateway(mapping_module):
    actions = _actions(mapping_module, _context(static_directory='/repo/dashboard/dist'))
    gateway = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include'][1]
    assert gateway['static_directory'] == '/repo/dashboard/dist'
    assert gateway['robot_mode'] == 'robot'


def test_robot_mapping_forwards_maps_directory(mapping_module):
    actions = _actions(mapping_module, _context(maps_directory='/data/maps'))
    gateway = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include'][1]
    assert gateway['maps_directory'] == '/data/maps'


def test_robot_mapping_shares_one_radar_token_with_the_gateway(mapping_module):
    actions = _actions(mapping_module, _context())
    radar = next(args for kind, args in actions if kind == 'process')
    gateway = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include'][1]
    token = radar['additional_env']['LIDAR_RADAR_TOKEN']
    assert len(token) >= 24
    assert gateway['lidar_radar_token'] == token
    assert gateway['lidar_radar_url'] == 'http://127.0.0.1:8768/'
    other = next(args for kind, args in _actions(mapping_module, _context())
                 if kind == 'process')
    assert other['additional_env']['LIDAR_RADAR_TOKEN'] != token
