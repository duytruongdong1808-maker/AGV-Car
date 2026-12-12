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
        'rviz': 'true', 'gateway': 'true',
        'drive': 'false', 'nav2': 'false',
        'mirror_scan': 'false',
        'mirror_scan_left_right': 'false',
        'telemetry_url': '',
        'sensor_transport': 'wifi', 'usb_scan_port': '8769',
        'slam': 'true', 'readiness_timeout': '60.0',
        'secret_file': '~/.config/orc_k2/drive_link_secret', **overrides,
    })
    return context


FOOTPRINT = {
    'lidar_x': 9.0, 'lidar_y': 9.0, 'lidar_yaw': 0.0,
    'half_length': 0.293, 'half_width': 0.181,
}


def _actions(module, context, real_profile=False):
    def include(source, **kwargs):
        return ('include', dict(kwargs, source=source))

    root = Path(__file__).resolve().parents[4]

    def share(name):
        if name == 'vehicle_lidar':
            return str(root)
        if name == 'vehicle_navigation':
            return str(root / 'ros2_ws/src/vehicle_navigation')
        return '/share'

    def mock_footprint(_path):
        return dict(FOOTPRINT)

    footprint = module.footprint_parameters if real_profile else mock_footprint
    with patch.object(module, 'Node', side_effect=lambda **kw: ('node', kw)), \
            patch.object(module, 'ExecuteProcess', side_effect=lambda **kw: ('process', kw)), \
            patch.object(module, 'PythonLaunchDescriptionSource', side_effect=str), \
            patch.object(module, 'IncludeLaunchDescription', side_effect=include), \
            patch.object(module, 'OnProcessExit', side_effect=lambda **kw: kw), \
            patch.object(
                module, 'RegisterEventHandler',
                side_effect=lambda event: ('handler', event),
            ), \
            patch.object(module, 'get_package_share_directory', side_effect=share), \
            patch.object(module, 'footprint_parameters', side_effect=footprint):
        return module._mapping_actions(context)


def _gateway_arguments(actions):
    for kind, args in actions:
        if kind != 'include':
            continue
        launch_arguments = dict(args['launch_arguments'])
        if 'robot_mode' in launch_arguments:
            return launch_arguments
    raise AssertionError('dashboard gateway include was not launched')


def test_robot_mapping_uses_wall_clock(mapping_module):
    actions = _actions(mapping_module, _context())
    nodes = [args for kind, args in actions if kind == 'node']
    assert nodes
    assert all(node['parameters'][0]['use_sim_time'] is False for node in nodes)
    includes = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include']
    assert len(includes) == 3
    assert all(args['use_sim_time'] == 'false' for args in includes)


@pytest.mark.parametrize(
    'nav2', ['false', 'true'],
)
def test_robot_mapping_uses_installed_rviz_profile(mapping_module, nav2):
    actions = _actions(mapping_module, _context(
        drive=nav2, nav2=nav2, rviz='true',
    ))
    rviz = next(args for kind, args in actions if kind == 'node'
                and args['package'] == 'rviz2')
    expected = (
        Path(__file__).resolve().parents[4]
        / 'ros2_ws/src/vehicle_navigation/rviz/navigation.rviz'
        if nav2 == 'true' else Path('/share/rviz/robot_mapping.rviz')
    )
    assert rviz['arguments'] == [
        '-d', str(expected),
    ]


def test_robot_mapping_wires_scan_and_odom_to_robot_host(mapping_module):
    actions = _actions(mapping_module, _context())
    process = next(args for kind, args in actions if kind == 'process')
    assert process['cmd'][-4:] == ['--robot-host', '10.0.0.5', '--robot-port', '8770']
    assert len(process['cmd']) == 5
    assert Path(process['cmd'][0].perform(_context())).name == 'radar'
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['odom_node']['parameters'] == [{
        'telemetry_url': 'http://10.0.0.5/status', 'use_sim_time': False,
    }]
    assert 'twist_mux' not in nodes
    assert 'drive_bridge' not in nodes
    assert 'nav_supervisor' not in nodes
    scan = nodes['scan_node']['parameters'][0]
    assert (scan['host'], scan['port'], scan['frame_id']) == ('127.0.0.1', 8769, 'lidar_link')
    assert scan['mirror_scan'] is False


def test_robot_mapping_enables_scan_mirroring(mapping_module):
    actions = _actions(mapping_module, _context(mirror_scan='true'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['scan_node']['parameters'][0]['mirror_scan'] is True
    assert nodes['footprint_filter']['parameters'][0]['mirror_scan'] is True


def test_robot_mapping_can_mirror_scan_left_right(mapping_module):
    actions = _actions(mapping_module, _context(mirror_scan_left_right='true'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    for executable in ('scan_node', 'footprint_filter'):
        params = nodes[executable]['parameters'][0]
        assert params['mirror_scan'] is False
        assert params['mirror_scan_left_right'] is True


def test_http_odometry_for_mapping_with_drive_enabled(mapping_module):
    url = 'http://10.0.0.5/status'
    actions = _actions(mapping_module, _context(drive='true', nav2='true', telemetry_url=url))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['odom_node']['parameters'][0]['publish_odometry'] is True
    assert nodes['odom_node']['parameters'][0]['telemetry_url'] == url
    assert nodes['drive_bridge']['parameters'][0]['publish_odometry'] is False


def test_drive_mode_gives_bridge_sole_odometry_authority(mapping_module):
    """Wire the wall-time mux and both bridge arguments in real drive mode."""
    actions = _actions(mapping_module, _context(drive='true', secret_file='/data/secret'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['odom_node']['parameters'][0]['publish_odometry'] is False
    assert nodes['drive_bridge']['package'] == 'vehicle_robot_link'
    assert nodes['drive_bridge']['parameters'] == [{
        'robot_host': '10.0.0.5', 'secret_file': '/data/secret', 'use_sim_time': False,
        'publish_odometry': True,
    }]
    assert nodes['nav_supervisor']['parameters'] == [{
        'use_sim_time': False, 'nav2': False, 'localization_mode': 'slam',
    }]
    mux = nodes['twist_mux']
    assert Path(mux['parameters'][0]) == Path('/share/config/twist_mux.yaml')
    assert mux['parameters'][1] == {'use_sim_time': False}
    assert mux['remappings'] == [('cmd_vel_out', '/cmd_vel')]


def test_nav2_requires_drive(mapping_module):
    with pytest.raises(ValueError, match='nav2:=true requires drive:=true'):
        _actions(mapping_module, _context(nav2='true'))


def test_real_drive_requires_supervised_gateway(mapping_module):
    with pytest.raises(ValueError, match='requires the operator gateway'):
        _actions(mapping_module, _context(drive='true', gateway='false'))


def test_real_profile_rejects_disabling_slam(mapping_module):
    with pytest.raises(ValueError, match='requires live SLAM'):
        _actions(mapping_module, _context(slam='false'))


def test_nav2_uses_real_robot_profile_on_wall_time(mapping_module):
    actions = _actions(mapping_module, _context(drive='true', nav2='true'))
    includes = [dict(args['launch_arguments']) for kind, args in actions if kind == 'include']
    assert includes[-1]['robot_mode'] == 'robot'
    assert includes[-1]['terminal_obstacle_stop'] == 'true'
    handler = next(args for kind, args in actions if kind == 'handler')
    navigation = handler['on_exit'](type('Event', (), {'returncode': 0})(), None)[0]
    assert dict(navigation[1]['launch_arguments']) == {
        'use_sim_time': 'false', 'real_robot': 'true',
        'robot_params_file': str(
            Path(__file__).resolve().parents[4] / 'config/robot/robot_params_real.yaml'
        ),
        'slam': 'true', 'fixed_path': 'true',
    }
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['nav_supervisor']['parameters'] == [{
        'use_sim_time': False, 'nav2': True, 'localization_mode': 'slam',
    }]


def test_live_slam_is_the_only_localizer_selected(mapping_module):
    """The real SLAM lane must not start a saved-map localizer beside SLAM."""
    actions = _actions(mapping_module, _context(drive='true', nav2='true', slam='true'))
    includes = [Path(args['source']).name for kind, args in actions if kind == 'include']
    assert includes.count('slam.launch.py') == 1
    assert 'localization.launch.py' not in includes
    assert 'map_server.launch.py' not in includes


def test_nav2_footprint_padding_matches_acceptance_buffer():
    import yaml

    root = Path(__file__).resolve().parents[4]
    nav_yaml = yaml.safe_load(
        (root / 'ros2_ws/src/vehicle_navigation/config/nav2_mecanum.yaml')
        .read_text(encoding='utf-8')
    )
    local = nav_yaml['local_costmap']['local_costmap']['ros__parameters']
    global_ = nav_yaml['global_costmap']['global_costmap']['ros__parameters']
    assert local['footprint_padding'] == pytest.approx(0.02)
    assert global_['footprint_padding'] == pytest.approx(0.02)


def test_robot_mapping_filters_footprint_before_slam(mapping_module):
    actions = _actions(mapping_module, _context(lidar_rpy='0 0 1.5'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    assert nodes['scan_node']['remappings'] == [('/scan', '/scan_raw')]
    box = nodes['footprint_filter']['parameters'][0]
    assert (box['lidar_x'], box['lidar_y'], box['lidar_yaw']) == (0.1, 0.2, 1.5)
    assert (box['half_length'], box['half_width']) == (0.293, 0.181)


def test_robot_mapping_defaults_to_real_profile_mount(mapping_module):
    import yaml

    root = Path(__file__).resolve().parents[4]
    profile = root / 'config/robot/robot_params_real.yaml'
    params = yaml.safe_load(profile.read_text(encoding='utf-8'))
    actions = _actions(mapping_module, _context(lidar_xyz='', lidar_rpy=''), real_profile=True)
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    args = nodes['static_transform_publisher']['arguments']
    values = {args[i]: args[i + 1] for i in range(0, len(args), 2)}
    assert (values['--frame-id'], values['--child-frame-id']) == (
        'base_footprint', 'lidar_link',
    )
    keys = ('--x', '--y', '--z', '--roll', '--pitch', '--yaw')
    assert [float(values[key]) for key in keys] == pytest.approx([
        params['lidar_offset_x'], params['lidar_offset_y'],
        params['chassis_center_z'] + params['lidar_offset_z'], 0, 0, params['lidar_offset_yaw'],
    ])
    box = nodes['footprint_filter']['parameters'][0]
    assert (box['lidar_x'], box['lidar_y'], box['lidar_yaw']) == pytest.approx((
        params['lidar_offset_x'], params['lidar_offset_y'], params['lidar_offset_yaw'],
    ))


def test_robot_mapping_explicit_mount_overrides_profile(mapping_module):
    context = _context(lidar_xyz='1 2 3', lidar_rpy='0.1 0.2 0.3')
    actions = _actions(mapping_module, context, real_profile=True)
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    args = nodes['static_transform_publisher']['arguments']
    assert args[:12] == ['--x', '1', '--y', '2', '--z', '3',
                         '--roll', '0.1', '--pitch', '0.2', '--yaw', '0.3']
    box = nodes['footprint_filter']['parameters'][0]
    assert (box['lidar_x'], box['lidar_y'], box['lidar_yaw']) == (1.0, 2.0, 0.3)


@pytest.mark.parametrize('xyz,rpy', [('', '0 0 0'), ('0 0 0', '')])
def test_robot_mapping_requires_both_mount_arguments(mapping_module, xyz, rpy):
    with pytest.raises(ValueError, match='lidar_xyz.*lidar_rpy'):
        _actions(mapping_module, _context(lidar_xyz=xyz, lidar_rpy=rpy))


def test_robot_mapping_shares_one_radar_token_with_the_gateway(mapping_module):
    actions = _actions(mapping_module, _context())
    radar = next(args for kind, args in actions if kind == 'process')
    gateway = _gateway_arguments(actions)
    token = radar['additional_env']['LIDAR_RADAR_TOKEN']
    assert len(token) >= 24
    assert gateway['lidar_radar_token'] == token
    assert gateway['lidar_radar_url'] == 'http://127.0.0.1:8768/'
    other = next(args for kind, args in _actions(mapping_module, _context())
                 if kind == 'process')
    assert other['additional_env']['LIDAR_RADAR_TOKEN'] != token


def test_operator_stack_does_not_start_web_server():
    """The retained RViz operator services must not need a web server."""
    src = Path(__file__).resolve().parents[2]
    node = (src / 'vehicle_dashboard_gateway/vehicle_dashboard_gateway/gateway.py').read_text()
    assert 'DashboardWebServer' not in node
    assert '_submit_operator_command' in node
    assert '/robot/operator_present' in node


def test_real_launch_declares_no_removed_features():
    src = Path(__file__).resolve().parents[1] / 'launch/robot_mapping.launch.py'
    source = src.read_text()
    forbidden = (
        'localization.launch.py', 'exploration_nav.xml',
        "'runtime_mode_manager'", "'explore'", "'maps_directory'",
    )
    assert not [value for value in forbidden if value in source]


@pytest.mark.parametrize('enabled', ['true', 'false'])
def test_robot_mapping_gates_saved_map_preview_with_operator_gateway(mapping_module, enabled):
    context = _context(gateway=enabled)
    preview, = [args for kind, args in _actions(mapping_module, context)
                if kind == 'include' and args['source'].endswith('map_preview.launch.py')]
    assert preview['condition'].evaluate(context) == (enabled == 'true')


def test_minimal_drive_has_one_guarded_velocity_path_and_readiness_failure_shuts_down(
    mapping_module,
):
    actions = _actions(mapping_module, _context(drive='true', nav2='true'))
    nodes = [args for kind, args in actions if kind == 'node']
    for name in ('drive_bridge', 'nav_supervisor', 'twist_mux', 'readiness_gate.py'):
        assert sum(node['executable'] == name for node in nodes) == 1
    final_publishers = [
        node['executable'] for node in nodes
        if any(dst == '/cmd_vel' for _, dst in node.get('remappings', []))
    ]
    assert final_publishers == ['twist_mux']
    handler = next(args for kind, args in actions if kind == 'handler')
    blocked, = handler['on_exit'](type('Event', (), {'returncode': 1})(), None)
    assert isinstance(blocked, mapping_module.EmitEvent)
    assert not [node for node in nodes if node['executable'] == 'return_home']



def test_usb_sensors_use_one_local_scan_and_odometry_authority(mapping_module):
    actions = _actions(mapping_module, _context(
        sensor_transport='usb', usb_scan_port='9876', gateway='false'))
    nodes = {args['executable']: args for kind, args in actions if kind == 'node'}
    scan = nodes['scan_node']['parameters'][0]
    assert scan['port'] == 9876
    assert scan['host'] == '127.0.0.1'
    assert scan['publish_usb_odometry'] is True
    assert 'odom_node' not in nodes
    assert 'drive_bridge' not in nodes
    assert not any(kind == 'process' for kind, _ in actions)


@pytest.mark.parametrize('overrides', [
    {'drive': 'true'}, {'nav2': 'true'}, {'gateway': 'true'},
    {'telemetry_url': 'http://10.0.0.5/status'},
])
def test_usb_trial_rejects_live_drive_and_wifi_fallback(mapping_module, overrides):
    options = {'sensor_transport': 'usb', 'gateway': 'false', **overrides}
    with pytest.raises(ValueError, match='USB sensor trial requires'):
        _actions(mapping_module, _context(**options))
