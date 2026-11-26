"""Map catalog, load, and initial-pose command safety regressions."""

import ast
from concurrent.futures import Future
import math
from pathlib import Path
from threading import RLock
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.exploration import ExplorationRun
from vehicle_dashboard_gateway.frontier import GridSnapshot, is_valid_viewpoint
from vehicle_dashboard_gateway.frames import occupancy_grid_payload
from vehicle_dashboard_gateway.map_catalog import list_saved_maps, resolve_saved_map
from vehicle_dashboard_gateway.navigation import NavigationLifecycle
from vehicle_dashboard_gateway.safety import RosFreshnessGate, TeleopSafety


SOURCE = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'
NOW = 100.0


class FakeInitialPose:
    def __init__(self):
        orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0)
        position = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.header = SimpleNamespace(frame_id='', stamp=None)
        self.pose = SimpleNamespace(
            pose=SimpleNamespace(
                position=position,
                orientation=orientation,
            ),
            covariance=None,
        )


class FakeMap:
    def __init__(self, cells=None):
        self.info = SimpleNamespace(
            width=2,
            height=2,
            resolution=0.1,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        self.data = cells if cells is not None else [0, -1, 100, 0]


class FakeLoadRequest:
    def __init__(self):
        self.map_url = ''


@pytest.fixture
def gateway(tmp_path):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    tree.body = [ast.parse('from __future__ import annotations').body[0]] + [
        item for item in tree.body if isinstance(item, ast.ClassDef)
        and item.name == 'DashboardGateway'
    ]
    load_response = SimpleNamespace(RESULT_SUCCESS=0)
    scope = {
        'Node': object,
        'Any': object,
        'Future': Future,
        'math': math,
        'time': SimpleNamespace(monotonic=lambda: NOW),
        'LoadMap': SimpleNamespace(Request=FakeLoadRequest, Response=load_response),
        'Trigger': SimpleNamespace(Request=lambda: SimpleNamespace()),
        'PoseWithCovarianceStamped': FakeInitialPose,
        'occupancy_grid_payload': occupancy_grid_payload,
        'list_saved_maps': list_saved_maps,
        'resolve_saved_map': resolve_saved_map,
        'GridSnapshot': GridSnapshot,
        'is_valid_viewpoint': is_valid_viewpoint,
        'EXPLORATION_MAP_MAX_AGE': 3.0,
        'MAP_LOAD_TIMEOUT_S': 10.0,
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    cls = scope['DashboardGateway']
    node = cls.__new__(cls)
    node.__dict__.update(
        _mode='robot', drive_mode='manual', _lock=RLock(),
        _navigation=NavigationLifecycle(), _goal_handle=None,
        _motion_pending=set(), _return_start=None, _stop_needed=False,
        _exploration=ExplorationRun(), _map_load_pending=None,
        _map_load_status='not_requested', _map_load_message=None,
        _loaded_map_name=None, _home_requires_revalidation=False,
        _map_load_completed_at=None, _initial_pose_after_map_at=None,
        _maps_directory=str(tmp_path), _map_catalog_cache_at=-math.inf,
        _map_catalog_cache=[], _map_catalog_error=None,
        _map_receipt=4, _map_ros_stamp_ns=100_000_000_000,
        _last_seen={'map': NOW}, _explore_clearance_m=0.05,
        _map={
            'width': 10, 'height': 10, 'resolution': 0.1,
            'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'data': tuple([0] * 100),
        },
        _drive_state=SimpleNamespace(
            message=lambda _now: {'payload': {
                'linked': True, 'armed': False, 'returning_home': False,
            }},
        ),
        _teleop=TeleopSafety(gate=RosFreshnessGate({'map_to_base': 0.45})),
        _localization_active=True,
        _localization_active_at=NOW,
        _save_map_client=SimpleNamespace(service_is_ready=lambda: False),
        _map_load_client=None,
        _initial_pose_publisher=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: SimpleNamespace(sec=100, nanosec=0),
        )),
        get_logger=lambda: SimpleNamespace(error=lambda _: None),
    )
    node._map_mode_name = lambda: 'localization'
    node._map_mode_name_impl = getattr(cls, '_map_mode_name').__get__(node)
    for method in (
        '_load_saved_map', '_on_map_load_service_result', '_maybe_finish_map_load',
        '_finish_map_load', '_supervise_map_load', '_set_initial_pose',
        '_exploration_grid', '_map_operation_error', '_map_manager_message',
        '_handle_command', '_on_set_home_completed',
    ):
        setattr(node, method, getattr(cls, method).__get__(node))
    return node


def test_map_load_accepts_only_catalog_filename(gateway, tmp_path):
    outside = tmp_path.parent / 'outside.yaml'
    outside.write_text('image: map.pgm\n', encoding='utf-8')

    result = gateway._load_saved_map('../outside.yaml', Future())

    assert 'regular YAML file' in result['error']
    assert gateway._map_load_pending is None


def test_load_waits_for_matching_fresh_map_then_invalidates_home(gateway, tmp_path):
    map_file = tmp_path / 'room.yaml'
    map_file.write_text('image: room.pgm\n', encoding='utf-8')
    service_future = Future()
    requests = []
    gateway._map_load_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: requests.append(request) or service_future,
    )
    completion = Future()

    assert gateway._load_saved_map('room.yaml', completion) is None
    assert requests[0].map_url == str(map_file)
    pending = gateway._map_load_pending
    returned_map = FakeMap()
    service_future.set_result(SimpleNamespace(result=0, map=returned_map))

    assert gateway._home_requires_revalidation
    assert gateway._map_load_completed_at == NOW
    assert gateway._map_load_pending is pending
    assert not completion.done()
    gateway._maybe_finish_map_load(gateway._map, 4)
    assert gateway._map_load_pending is pending

    payload = occupancy_grid_payload(returned_map)
    payload['data'] = tuple(payload['data'])
    gateway._maybe_finish_map_load(payload, 5)

    assert completion.result() == {}
    assert gateway._map_load_pending is None
    assert gateway._map_load_status == 'loaded'
    assert gateway._loaded_map_name == 'room.yaml'
    assert gateway._home_requires_revalidation
    assert gateway._initial_pose_after_map_at is None


def test_accepted_map_load_keeps_home_invalid_if_map_topic_never_matches(
    gateway, tmp_path,
):
    map_file = tmp_path / 'room.yaml'
    map_file.write_text('image: room.pgm\n', encoding='utf-8')
    service_future = Future()
    gateway._map_load_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: service_future,
    )
    completion = Future()
    gateway._home_requires_revalidation = False
    gateway._loaded_map_name = 'old.yaml'
    gateway._load_saved_map('room.yaml', completion)

    service_future.set_result(SimpleNamespace(result=0, map=FakeMap()))
    assert gateway._home_requires_revalidation
    assert gateway._loaded_map_name is None

    gateway._supervise_map_load(NOW + 11.0)

    assert completion.result()['error']
    assert gateway._home_requires_revalidation
    assert gateway._loaded_map_name is None
    status = gateway._map_manager_message()['payload']
    assert status['canLoad']
    assert not status['canSetInitialPose']

    gateway._initial_pose_publisher = SimpleNamespace(publish=lambda _: None)
    result = gateway._set_initial_pose({
        'x': 0.55, 'y': 0.55, 'yaw': 0.0,
        'sigma_x': 0.2, 'sigma_y': 0.2, 'sigma_yaw': 0.1,
    })
    assert 'confirm the loaded map update' in result['error']


def test_set_home_is_blocked_while_map_load_is_pending(gateway):
    gateway._map_load_pending = {'name': 'room.yaml'}

    result = gateway._handle_command({'type': 'set_home'}, Future())

    assert result == {'error': 'map loading is in progress'}


def test_set_home_requires_disarmed_drive_and_fresh_post_pose_localization(gateway):
    gateway._home_requires_revalidation = True
    gateway._loaded_map_name = 'room.yaml'
    gateway._initial_pose_after_map_at = NOW - 0.1
    gateway._last_seen['map_to_base'] = NOW
    gateway._home_services = {'set_home': object()}
    gateway._cancel_auto_return_home = lambda *_: None
    gateway._request_service = lambda *_args, **_kwargs: None
    completion = Future()

    assert gateway._handle_command({'type': 'set_home'}, completion) is None
    completion.set_result({})
    assert not gateway._home_requires_revalidation

    gateway._home_requires_revalidation = True
    gateway._initial_pose_after_map_at = NOW - 0.1
    gateway._last_seen['map_to_base'] = NOW
    gateway._drive_state = SimpleNamespace(message=lambda _now: {'payload': {
        'linked': True, 'armed': True, 'returning_home': False,
    }})

    result = gateway._handle_command({'type': 'set_home'}, Future())

    assert 'Disarm' in result['error']


def test_map_load_timeout_fails_command_and_cancels_service_future(gateway, tmp_path):
    map_file = tmp_path / 'room.yaml'
    map_file.write_text('image: room.pgm\n', encoding='utf-8')
    service_future = Future()
    gateway._map_load_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: service_future,
    )
    completion = Future()
    gateway._load_saved_map('room.yaml', completion)

    gateway._supervise_map_load(NOW + 11.0)

    assert service_future.cancelled()
    assert completion.result()['error'] == (
        'map load timed out waiting for map_server or a matching /map update'
    )
    assert gateway._map_load_status == 'failed'


def test_initial_pose_uses_operator_values_and_covariance(gateway):
    published = []
    gateway._initial_pose_publisher = SimpleNamespace(publish=published.append)
    command = {
        'x': 0.55, 'y': 0.55, 'yaw': 0.6,
        'sigma_x': 0.2, 'sigma_y': 0.3, 'sigma_yaw': 0.1,
    }
    gateway._home_requires_revalidation = True
    gateway._loaded_map_name = 'room.yaml'

    result = gateway._set_initial_pose(command)

    assert result == {}
    message = published[0]
    assert message.header.frame_id == 'map'
    assert message.pose.pose.position.x == command['x']
    assert message.pose.pose.position.y == command['y']
    assert message.pose.pose.orientation.z == pytest.approx(math.sin(command['yaw'] / 2))
    assert message.pose.pose.orientation.w == pytest.approx(math.cos(command['yaw'] / 2))
    assert message.pose.covariance[0] == pytest.approx(command['sigma_x'] ** 2)
    assert message.pose.covariance[7] == pytest.approx(command['sigma_y'] ** 2)
    assert message.pose.covariance[35] == pytest.approx(command['sigma_yaw'] ** 2)
    assert gateway._initial_pose_after_map_at == NOW


def test_initial_pose_rejects_occupied_map_cell(gateway):
    published = []
    gateway._initial_pose_publisher = SimpleNamespace(publish=published.append)
    grid = [0] * 100
    grid[5 * 10 + 5] = 100
    gateway._map['data'] = tuple(grid)

    result = gateway._set_initial_pose({
        'x': 0.55, 'y': 0.55, 'yaw': 0.0,
        'sigma_x': 0.2, 'sigma_y': 0.2, 'sigma_yaw': 0.1,
    })

    assert 'known free map' in result['error']
    assert published == []


def test_catalog_message_reports_modes_and_disarm_gate(gateway, tmp_path):
    (tmp_path / 'room.yaml').write_text('image: room.pgm\n', encoding='utf-8')
    gateway._drive_state = SimpleNamespace(message=lambda _now: {'payload': {
        'linked': True, 'armed': True, 'returning_home': False,
    }})
    gateway._map_load_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._initial_pose_publisher = object()

    message = gateway._map_manager_message()

    assert message['type'] == 'map_manager'
    assert message['payload']['mode'] == 'localization'
    assert message['payload']['maps'][0]['name'] == 'room.yaml'
    assert not message['payload']['canLoad']
    assert 'Disarm' in message['payload']['loadReason']


def test_map_mode_detection_requires_one_fresh_localization_authority(gateway):
    gateway._map_load_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._save_map_client = SimpleNamespace(service_is_ready=lambda: False)
    assert gateway._map_mode_name_impl() == 'localization'

    gateway._localization_active_at = NOW - 2.0
    assert gateway._map_mode_name_impl() == 'unknown'

    gateway._localization_active = False
    gateway._map_load_client = SimpleNamespace(service_is_ready=lambda: False)
    gateway._save_map_client = SimpleNamespace(service_is_ready=lambda: True)
    assert gateway._map_mode_name_impl() == 'mapping'

    gateway._map_load_client = SimpleNamespace(service_is_ready=lambda: True)
    assert gateway._map_mode_name_impl() == 'unknown'
