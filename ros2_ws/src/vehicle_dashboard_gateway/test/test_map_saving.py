from concurrent.futures import Future
from datetime import datetime
from pathlib import Path
from threading import Event, RLock
from types import SimpleNamespace

import pytest


def test_map_base_path_format():
    from vehicle_dashboard_gateway.hardware_status import map_base_path

    assert map_base_path('~/maps', datetime(2026, 11, 18, 7, 8, 9)) == str(
        Path.home() / 'maps' / 'map-20261118-070809'
    )


class _Response(Future):
    def __init__(self):
        super().__init__()
        self.callback_registered = Event()

    def add_done_callback(self, fn):
        super().add_done_callback(fn)
        self.callback_registered.set()


class _Client:
    def __init__(self):
        self.ready = True
        self.request = None
        self.response = _Response()

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.request = request
        return self.response


@pytest.fixture
def gateway(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    # Bind the command methods to a plain object so tests need no spinning ROS node.
    node = SimpleNamespace(
        _mode='robot',
        _maps_directory=str(tmp_path / 'maps'),
        _stop_needed=False,
        _lock=RLock(),
        _map_save_pending=None,
        _slam_graph_node_count=None,
        _slam_graph_nodes=None,
        _slam_graph_edges=None,
        _slam_graph_updated_at=float('-inf'),
        _save_map_client=_Client(),
        _serialize_map_client=_Client(),
    )
    for method in (
        '_handle_command', '_runtime_mode_command_error', '_save_map', '_start_map_save',
        '_on_map_saved',
        '_on_map_serialized', '_write_saved_map_metadata',
        '_metadata_graph_node_anchors', '_metadata_graph_edge_anchors',
    ):
        setattr(node, method, getattr(DashboardGateway, method).__get__(node))
    return node


def _request_save(gateway, completion):
    return gateway._handle_command({'type': 'save_map', 'requestId': 'save-1'}, completion)


def test_save_map_reports_service_failure(gateway):
    completion = Future()
    assert _request_save(gateway, completion) is None
    assert gateway._save_map_client.response.callback_registered.wait(2)
    gateway._save_map_client.response.set_result(SimpleNamespace(result=1))
    assert 'no map' in completion.result(timeout=2)['error']
    assert gateway._serialize_map_client.request is None

    gateway._save_map_client.ready = False
    assert 'unavailable' in _request_save(gateway, Future())['error']
    gateway._save_map_client.ready = True
    gateway._serialize_map_client.ready = False
    assert 'unavailable' in _request_save(gateway, Future())['error']


@pytest.mark.parametrize('serialize_result', [0, 255])
def test_save_map_waits_for_both_services(gateway, serialize_result):
    completion = Future()
    assert _request_save(gateway, completion) is None
    assert gateway._save_map_client.response.callback_registered.wait(2)
    base = Path(gateway._save_map_client.request.name.data)
    assert base.parent == Path(gateway._maps_directory)
    assert base.parent.is_dir()
    assert not completion.done()
    assert gateway._serialize_map_client.request is None
    assert _request_save(gateway, Future()) == {'error': 'a map save is already in progress'}

    gateway._save_map_client.response.set_result(SimpleNamespace(result=0))
    assert gateway._serialize_map_client.request.filename == str(base)
    assert not completion.done()
    if serialize_result == 0:
        base.with_suffix('.yaml').write_text(
            f'image: {base.name}.pgm\n'
            'mode: trinary\n'
            'resolution: 0.05\n'
            'origin: [0.0, 0.0, 0.0]\n'
            'negate: 0\n'
            'occupied_thresh: 0.65\n'
            'free_thresh: 0.25\n',
            encoding='utf-8',
        )
        base.with_suffix('.pgm').write_bytes(b'P5\n1 1\n255\n\x7f')
        Path(f'{base}.posegraph').write_bytes(b'serialized pose graph')
        Path(f'{base}.data').write_bytes(b'serialized scan data')
    gateway._serialize_map_client.response.set_result(SimpleNamespace(result=serialize_result))
    response = completion.result(timeout=2)
    if serialize_result == 0:
        assert response == {}
    else:
        assert 'failed to write' in response['error']


def test_simulation_saves_map_when_slam_services_are_available(gateway):
    gateway._mode = 'simulation'
    completion = Future()
    assert _request_save(gateway, completion) is None
    assert gateway._save_map_client.response.callback_registered.wait(2)
    gateway._save_map_client.response.set_result(SimpleNamespace(result=1))
    assert 'no map' in completion.result(timeout=2)['error']


@pytest.fixture
def working_map(gateway):
    import time

    from vehicle_dashboard_gateway.gateway import DashboardGateway
    from vehicle_dashboard_gateway.safety import RosFreshnessGate

    gateway._working_home = None
    gateway._working_reset = None
    gateway._working_reset_uncertain = False
    gateway._working_reset_client = _Client()
    gateway._slam_graph_receipt = 8
    gateway._map = {'data': (0, 100)}
    gateway._map_ros_stamp_ns = 10
    gateway._last_seen = dict.fromkeys(('map', 'map_to_base', 'odom'), time.monotonic())
    gateway._pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.2}
    gateway._velocity = dict.fromkeys(('vx', 'vy', 'wz'), 0.0)
    gateway._teleop = SimpleNamespace(gate=RosFreshnessGate())
    gateway._drive_state = SimpleNamespace(message=lambda _: {'payload': {'ps4_active': False}})
    gateway._map_operation_error = lambda *_args, **_kwargs: None
    gateway.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10))
    gateway._terminal_obstacle_stop = True
    for method in (
        '_stationary_mapping_error', '_working_home_pose', '_remove_working_map',
        '_poll_working_reset', '_finish_working_reset',
    ):
        setattr(gateway, method, getattr(DashboardGateway, method).__get__(gateway))
    return gateway


@pytest.mark.parametrize('mode', ['robot', 'simulation'])
def test_home_is_recorded_only_while_stationary_and_staging_uses_recorded_pose(working_map, mode):
    working_map._mode = mode
    working_map._terminal_obstacle_stop = mode == 'robot'
    assert 'Set Home' in working_map._handle_command({'type': 'stage_home'}, Future())['error']
    working_map._velocity['vx'] = 0.1
    assert 'Stop the robot' in working_map._handle_command({'type': 'set_home'}, Future())['error']
    working_map._velocity['vx'] = 0.0
    home = working_map._handle_command({'type': 'set_home'}, Future())['home']
    working_map._pose['x'] += 3.0
    assert working_map._handle_command({'type': 'stage_home'}, Future()) == {'home': home}


def test_remove_working_map_invalidates_home_and_waits_for_fresh_graph(working_map):
    from slam_toolbox.srv import Reset

    working_map._handle_command({'type': 'set_home'}, Future())
    completion = Future()
    assert working_map._handle_command({'type': 'remove_working_map'}, completion) is None
    assert working_map._working_home is None
    assert 'fresh working map' in working_map._handle_command({'type': 'drive_arm'}, Future())['error']
    working_map._working_reset_client.response.set_result(
        SimpleNamespace(result=Reset.Response.RESULT_SUCCESS),
    )
    working_map._map_ros_stamp_ns = 11
    working_map._slam_graph_node_count = 1
    working_map._poll_working_reset(working_map._working_reset['deadline'] - 1)
    assert not completion.done()
    working_map._slam_graph_receipt += 1
    working_map._poll_working_reset(working_map._working_reset['deadline'] - 1)
    assert completion.result() == {}
    assert not working_map._working_reset_uncertain


def test_unconfirmed_reset_leaves_autonomous_start_blocked(working_map):
    completion = Future()
    working_map._handle_command({'type': 'remove_working_map'}, completion)
    working_map._poll_working_reset(working_map._working_reset['deadline'])
    assert 'did not confirm' in completion.result()['error']
    assert 'fresh working map' in working_map._handle_command({'type': 'navigate_goal'}, Future())['error']
