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
from vehicle_dashboard_gateway.map_catalog import create_saved_map_metadata
from vehicle_dashboard_gateway.map_catalog import list_saved_maps, resolve_saved_map
from vehicle_dashboard_gateway.map_catalog import resolve_saved_map_bundle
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
        self.header = SimpleNamespace(frame_id='map')
        self.info = SimpleNamespace(
            width=20,
            height=20,
            resolution=0.1,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        )
        self.data = cells if cells is not None else [0] * 400


class FakeLoadRequest:
    def __init__(self):
        self.map_url = ''


class FakeDeserializeRequest:
    START_AT_GIVEN_POSE = 2

    def __init__(self):
        self.filename = ''
        self.match_type = 0
        self.initial_pose = SimpleNamespace(x=0.0, y=0.0, theta=0.0)


class ImmediateThread:
    def __init__(self, *, target, args, daemon):
        self.target = target
        self.args = args

    def start(self):
        self.target(*self.args)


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
        'Path': Path,
        'threading': SimpleNamespace(Thread=ImmediateThread),
        'math': math,
        'time': SimpleNamespace(monotonic=lambda: NOW),
        'LoadMap': SimpleNamespace(Request=FakeLoadRequest, Response=load_response),
        'DeserializePoseGraph': SimpleNamespace(
            Request=FakeDeserializeRequest, Response=SimpleNamespace(),
        ),
        'Trigger': SimpleNamespace(Request=lambda: SimpleNamespace()),
        'PoseWithCovarianceStamped': FakeInitialPose,
        'occupancy_grid_payload': occupancy_grid_payload,
        'list_saved_maps': list_saved_maps,
        'resolve_saved_map': resolve_saved_map,
        'resolve_saved_map_bundle': resolve_saved_map_bundle,
        'GridSnapshot': GridSnapshot,
        'is_valid_viewpoint': is_valid_viewpoint,
        'EXPLORATION_MAP_MAX_AGE': 3.0,
        'EXPLORATION_SCAN_MAX_AGE': 1.5,
        'MAP_LOAD_TIMEOUT_S': 10.0,
        'MAP_EXTEND_TIMEOUT_S': 20.0,
        'SLAM_GRAPH_VISUALIZATION_MAX_AGE': 15.0,
        'SLAM_GRAPH_ANCHOR_TOLERANCE_M': 0.5,
        'SLAM_RESTORE_POSITION_TOLERANCE_M': 0.5,
        'SLAM_RESTORE_YAW_TOLERANCE_RAD': 0.349,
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
        _map_extend_pending=None, _map_extend_status='not_requested',
        _map_extend_message=None, _map_extend_lockout=False, _map_save_pending=None,
        _map_preview_pending=None, _map_preview_receipt=0, _map_preview=None,
        _map_preview_loaded_name=None, _map_preview_map_id=None,
        _map_preview_graph_node_count=None, _map_preview_graph_anchors=None,
        _map_preview_graph_edges=None,
        _map_preview_status='not_requested', _map_preview_message=None,
        _map_base_stamp_ns=100_000_000_000, _slam_pose_stamp_ns=0,
        _slam_pose=None, _scan_stamp_ns=100_000_000_000,
        _scan_receipt=0, _slam_graph_receipt=0, _slam_graph_node_count=None,
        _slam_graph_updated_at=-math.inf, _slam_graph_nodes=None,
        _slam_graph_edges=None,
        _loaded_map_name=None, _home_requires_revalidation=False,
        _exploration_home_pose=None,
        _map_load_completed_at=None, _initial_pose_after_map_at=None,
        _maps_directory=str(tmp_path), _map_catalog_cache_at=-math.inf,
        _map_catalog_cache=[], _map_catalog_error=None,
        _map_receipt=4, _map_ros_stamp_ns=100_000_000_000,
        _last_seen={'map': NOW, 'odom': NOW, 'scan': NOW}, _explore_clearance_m=0.05,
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
        _teleop=TeleopSafety(gate=RosFreshnessGate({
            'map_to_base': 0.45, 'odom': 0.45,
        })),
        _localization_active=True,
        _localization_active_at=NOW,
        _save_map_client=SimpleNamespace(service_is_ready=lambda: False),
        _deserialize_map_client=SimpleNamespace(service_is_ready=lambda: False),
        _map_load_client=None,
        _map_preview_client=SimpleNamespace(service_is_ready=lambda: False),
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
        '_preview_saved_map', '_map_preview_error', '_on_map_preview_loaded',
        '_on_saved_map_preview', '_maybe_finish_map_preview', '_finish_map_preview',
        '_on_slam_graph',
        '_metadata_graph_node_anchors', '_metadata_graph_edge_anchors',
        '_slam_graph_anchors_match', '_slam_graph_edges_match',
        '_supervise_map_preview', '_extend_saved_map', '_map_extend_error',
        '_map_extend_pose_error', '_on_map_extended',
        '_maybe_finish_map_extend', '_record_map_extend_home',
        '_on_map_extend_home_set', '_finish_map_extend', '_supervise_map_extend',
        '_exploration_grid', '_map_operation_error', '_map_manager_message',
        '_exploration_readiness_error',
        '_handle_command', '_on_set_home_completed',
    ):
        setattr(node, method, getattr(cls, method).__get__(node))
    return node


def _write_verified_bundle(directory, name='office.yaml', graph_nodes=None):
    (directory / name).write_text(
        'image: office.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n',
        encoding='utf-8',
    )
    (directory / 'office.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    (directory / 'office.posegraph').write_bytes(b'posegraph')
    (directory / 'office.data').write_bytes(b'data')
    graph_nodes = graph_nodes or [
            {'id': 0, 'x': 0.1, 'y': 0.2},
            {'id': 1, 'x': 1.0, 'y': 0.2},
            {'id': 2, 'x': 1.5, 'y': 0.2},
    ]
    graph_edges = [
        {
            'x1': source['x'], 'y1': source['y'],
            'x2': target['x'], 'y2': target['y'],
        }
        for source, target in zip(graph_nodes, graph_nodes[1:])
    ]
    return create_saved_map_metadata(
        str(directory), name, len(graph_nodes),
        graph_node_anchors=graph_nodes,
        graph_edge_anchors=graph_edges,
    )


def _select_preview(gateway, directory, name='office.yaml'):
    bundle = resolve_saved_map_bundle(str(directory), name)
    gateway._map_preview_loaded_name = name
    gateway._map_preview_map_id = bundle['map_id']
    gateway._map_preview_graph_node_count = bundle['graph_node_count']
    gateway._map_preview_graph_anchors = bundle['graph_node_anchors']
    gateway._map_preview_graph_edges = bundle['graph_edge_anchors']
    gateway._map_preview_status = 'ready'
    gateway._map_preview = occupancy_grid_payload(FakeMap())
    gateway._map_preview['data'] = tuple(gateway._map_preview['data'])


def test_preview_loads_verified_map_and_exposes_its_identity(gateway, tmp_path):
    bundle = _write_verified_bundle(tmp_path)
    service_future = Future()
    requests = []
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: (requests.append(request) or service_future),
    )
    completion = Future()

    assert gateway._preview_saved_map({'name': 'office.yaml'}, completion) is None
    assert requests[0].map_url == str(tmp_path / 'office.yaml')
    service_future.set_result(SimpleNamespace(result=0, map=FakeMap()))
    assert not completion.done()
    gateway._on_saved_map_preview(FakeMap())

    assert completion.result() == {}
    assert gateway._map_preview_loaded_name == 'office.yaml'
    assert gateway._map_preview_map_id == bundle['map_id']
    assert gateway._map_preview_graph_node_count == 3
    assert gateway._map_preview_status == 'ready'


def test_extend_pose_requires_selected_preview_identity_and_free_clearance(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    command = {
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.2,
    }

    assert gateway._map_extend_pose_error(command) is None
    assert 'yaw must be within' in gateway._map_extend_pose_error({
        **command, 'yaw': 4.0,
    })
    assert 'keep its map identity selected' in gateway._map_extend_pose_error({
        **command, 'map_id': '00000000-0000-0000-0000-000000000000',
    })
    assert 'known free area with footprint clearance' in gateway._map_extend_pose_error({
        **command, 'x': 30.0,
    })


def test_extend_map_requires_mapping_mode_disarmed_link_and_verified_bundle(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)

    assert gateway._map_extend_error(NOW) is None
    gateway._map_mode_name = lambda: 'localization'
    assert 'Mapping mode' in gateway._map_extend_error(NOW)
    gateway._map_mode_name = lambda: 'mapping'
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: False)
    assert 'deserialize_map is unavailable' in gateway._map_extend_error(NOW)
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._drive_state = SimpleNamespace(message=lambda _now: {'payload': {
        'linked': True, 'armed': True, 'returning_home': False,
    }})
    assert 'Disarm' in gateway._map_extend_error(NOW)
    gateway._drive_state = SimpleNamespace(message=lambda _now: {'payload': None})
    assert 'fresh robot drive link' in gateway._map_extend_error(NOW)
    gateway._drive_state = SimpleNamespace(message=lambda _now: {'payload': {
        'linked': True, 'armed': False, 'returning_home': False,
    }})
    assert gateway._map_extend_error(NOW) is None
    gateway._drive_control_pending = True
    assert 'arm or disarm command' in gateway._map_extend_error(NOW)
    gateway._drive_control_pending = False
    gateway._last_seen['scan'] = NOW - 2.0
    assert 'LiDAR scan is stale' in gateway._map_extend_error(NOW)
    gateway._last_seen['scan'] = NOW
    gateway._exploration.state = 'paused'
    assert 'Auto Mapping' in gateway._map_extend_error(NOW)


def test_manager_disables_extend_without_pose_graph_node_count(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    create_saved_map_metadata(str(tmp_path), 'office.yaml', None)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)

    payload = gateway._map_manager_message()['payload']

    assert not payload['canExtend']
    assert 'at least two graph nodes' in payload['extendReason']


def test_manager_rejects_graph_count_without_identity_anchors(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    create_saved_map_metadata(str(tmp_path), 'office.yaml', 3)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)

    payload = gateway._map_manager_message()['payload']

    assert not payload['canExtend']
    assert 'graph identity' in payload['extendReason']


def test_manager_disables_extend_for_incomplete_node_edge_signature(gateway, tmp_path):
    (tmp_path / 'office.yaml').write_text(
        'image: office.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n',
        encoding='utf-8',
    )
    (tmp_path / 'office.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    (tmp_path / 'office.posegraph').write_bytes(b'posegraph')
    (tmp_path / 'office.data').write_bytes(b'data')
    create_saved_map_metadata(
        str(tmp_path), 'office.yaml', 3,
        graph_node_anchors=[
            {'id': 0, 'x': 0.1, 'y': 0.2},
            {'id': 1, 'x': 1.0, 'y': 0.2},
            {'id': 2, 'x': 1.5, 'y': 0.2},
        ],
    )
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)

    payload = gateway._map_manager_message()['payload']

    assert not payload['canExtend']
    assert 'graph identity' in payload['extendReason']


def test_extend_rejects_graph_count_without_anchors_before_service_call(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    create_saved_map_metadata(str(tmp_path), 'office.yaml', 3)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    calls = []
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: calls.append(request),
    )
    completion = Future()

    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)

    assert 'complete node and edge identity' in completion.result()['error']
    assert not calls


def test_graph_visualization_records_all_pose_graph_nodes_and_edges(gateway):
    gateway._on_slam_graph(SimpleNamespace(markers=[
        SimpleNamespace(
            ns='slam_toolbox', action=0, id=0,
            pose=SimpleNamespace(position=SimpleNamespace(x=0.1, y=0.2)),
        ),
        SimpleNamespace(
            ns='slam_toolbox', action=0, id=1,
            pose=SimpleNamespace(position=SimpleNamespace(x=1.0, y=0.2)),
        ),
        SimpleNamespace(
            ns='slam_toolbox_edges', action=0,
            points=[
                SimpleNamespace(x=0.1, y=0.2),
                SimpleNamespace(x=1.0, y=0.2),
            ],
        ),
        SimpleNamespace(ns='slam_toolbox', action=3),
    ]))

    assert gateway._slam_graph_node_count == 2
    assert gateway._slam_graph_nodes == [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
    ]
    assert gateway._slam_graph_edges == [{
        'x1': 0.1, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2,
    }]
    assert gateway._slam_graph_receipt == 1
    assert gateway._slam_graph_updated_at == NOW


def test_graph_identity_matches_every_edge_independent_of_endpoint_order(gateway):
    expected = [{
        'x1': 0.1, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2,
    }, {
        'x1': 1.0, 'y1': 0.2, 'x2': 1.5, 'y2': 0.2,
    }]
    actual = [{
        'x1': 1.5, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2,
    }, {
        'x1': 1.0, 'y1': 0.2, 'x2': 0.1, 'y2': 0.2,
    }]

    assert gateway._slam_graph_edges_match(expected, actual)
    assert not gateway._slam_graph_edges_match(expected, actual[:1])


def test_graph_identity_rejects_duplicate_live_node_ids(gateway):
    assert not gateway._slam_graph_anchors_match([
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
    ], [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
        {'id': 1, 'x': 1.5, 'y': 0.2},
    ])


def test_auto_mapping_waits_for_home_after_map_restore(gateway):
    gateway._explore_enabled = True
    gateway.drive_mode = 'auto'
    gateway._operator_present = lambda _now: True
    gateway._navigate = SimpleNamespace(server_is_ready=lambda: True)
    gateway._home_requires_revalidation = True

    error = gateway._exploration_readiness_error(NOW, for_start=True)

    assert error == 'set Home again after restoring the map before Auto Mapping'


def test_extend_map_deserializes_verified_graph_at_operator_pose(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    requests = []
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: (requests.append(request) or service_future),
    )
    home_future = Future()
    home_requests = []
    gateway._home_services = {
        'set_home': SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda request: home_requests.append(request) or home_future,
        ),
    }
    completion = Future()

    result = gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.5,
    }, completion)

    assert result is None
    assert len(requests) == 1
    request = requests[0]
    assert request.filename == str(tmp_path / 'office')
    assert request.match_type == FakeDeserializeRequest.START_AT_GIVEN_POSE
    assert request.initial_pose.x == 0.45
    assert request.initial_pose.y == 0.45
    assert request.initial_pose.theta == 0.5
    assert gateway._map_extend_status == 'extending'
    assert 'in progress' in gateway._handle_command(
        {'type': 'drive_arm'}, Future(),
    )['error']
    service_future.set_result(SimpleNamespace())
    assert not completion.done()
    assert gateway._map_extend_pending['service_succeeded']
    pending = gateway._map_extend_pending
    gateway._last_seen['scan'] = NOW
    gateway._last_seen['map_to_base'] = NOW
    gateway._scan_receipt = 1
    gateway._scan_stamp_ns = 100_000_000_001
    pending['first_scan_stamp_ns'] = 100_000_000_001
    gateway._slam_pose = {'x': 0.45, 'y': 0.45, 'yaw': 0.5}
    gateway._slam_pose_stamp_ns = 100_000_000_001
    gateway._map_base_stamp_ns = 100_000_000_001
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 3
    gateway._slam_graph_updated_at = NOW
    gateway._slam_graph_nodes = [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
        {'id': 2, 'x': 1.5, 'y': 0.2},
    ]
    gateway._slam_graph_edges = [
        {'x1': 0.1, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2},
        {'x1': 1.0, 'y1': 0.2, 'x2': 1.5, 'y2': 0.2},
    ]
    gateway._maybe_finish_map_extend(5)
    assert not completion.done()
    assert len(home_requests) == 1
    home_future.set_result(SimpleNamespace(success=True, message='Home set'))
    assert completion.result() == {}
    assert gateway._map_extend_pending is None
    assert gateway._map_extend_status == 'extended'
    assert not gateway._home_requires_revalidation
    assert gateway._loaded_map_name == 'office.yaml'
    assert gateway._exploration_home_pose == {
        'x': 0.45, 'y': 0.45, 'yaw': 0.5,
    }


def test_extend_rejects_a_fresh_scan_far_from_the_selected_pose(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._mode = 'simulation'
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.5,
    }, completion)
    service_future.set_result(SimpleNamespace())
    pending = gateway._map_extend_pending
    gateway._last_seen['scan'] = NOW
    gateway._last_seen['map_to_base'] = NOW
    gateway._scan_receipt = 1
    gateway._scan_stamp_ns = 100_000_000_001
    pending['first_scan_stamp_ns'] = 100_000_000_001
    gateway._slam_pose = {'x': 1.2, 'y': 1.2, 'yaw': -1.0}
    gateway._slam_pose_stamp_ns = 100_000_000_001
    gateway._map_base_stamp_ns = 100_000_000_001
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 3
    gateway._slam_graph_nodes = [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
        {'id': 2, 'x': 1.5, 'y': 0.2},
    ]
    gateway._slam_graph_edges = [
        {'x1': 0.1, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2},
        {'x1': 1.0, 'y1': 0.2, 'x2': 1.5, 'y2': 0.2},
    ]
    gateway._slam_graph_updated_at = NOW

    gateway._maybe_finish_map_extend(5)

    assert completion.done()
    assert 'did not align with the selected pose' in completion.result()['error']
    assert not gateway._map_extend_lockout


def test_existing_graph_with_unsampled_node_mismatch_cannot_confirm_bundle(
    gateway, tmp_path,
):
    saved_nodes = [
        {'id': node_id, 'x': float(node_id), 'y': 0.0}
        for node_id in range(6)
    ]
    _write_verified_bundle(tmp_path, graph_nodes=saved_nodes)
    _select_preview(gateway, tmp_path)
    gateway._mode = 'simulation'
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.5,
    }, completion)
    service_future.set_result(SimpleNamespace())
    pending = gateway._map_extend_pending
    gateway._last_seen['scan'] = NOW
    gateway._last_seen['map_to_base'] = NOW
    gateway._scan_receipt = 1
    gateway._scan_stamp_ns = 100_000_000_001
    pending['first_scan_stamp_ns'] = 100_000_000_001
    gateway._slam_pose = {'x': 0.45, 'y': 0.45, 'yaw': 0.5}
    gateway._slam_pose_stamp_ns = 100_000_000_001
    gateway._map_base_stamp_ns = 100_000_000_001
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 6
    gateway._slam_graph_nodes = [
        *saved_nodes[:3],
        {'id': 3, 'x': 3.0, 'y': 0.0},
        {'id': 4, 'x': 4.0, 'y': 0.0},
        {'id': 5, 'x': 5.0, 'y': 2.0},
    ]
    gateway._slam_graph_edges = [
        {
            'x1': source['x'], 'y1': source['y'],
            'x2': target['x'], 'y2': target['y'],
        }
        for source, target in zip(saved_nodes, saved_nodes[1:])
    ]
    gateway._slam_graph_updated_at = NOW

    gateway._maybe_finish_map_extend(5)
    gateway._supervise_map_extend(NOW + 21.0)

    assert 'did not confirm the selected saved pose graph' in completion.result()['error']
    assert gateway._map_extend_lockout
    assert gateway._exploration_home_pose is None


def test_existing_graph_with_same_nodes_but_different_edges_cannot_confirm_bundle(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._mode = 'simulation'
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.5,
    }, completion)
    service_future.set_result(SimpleNamespace())
    pending = gateway._map_extend_pending
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 3
    gateway._slam_graph_nodes = [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
        {'id': 2, 'x': 1.5, 'y': 0.2},
    ]
    gateway._slam_graph_edges = [{
        'x1': 0.1, 'y1': 0.2, 'x2': 1.5, 'y2': 0.2,
    }]
    gateway._slam_graph_updated_at = NOW

    gateway._maybe_finish_map_extend(5)
    gateway._supervise_map_extend(NOW + 21.0)

    assert 'did not confirm the selected saved pose graph' in completion.result()['error']
    assert gateway._map_extend_lockout


def test_extend_map_rejects_legacy_or_tampered_bundle(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    (tmp_path / 'office.data').write_bytes(b'changed')
    gateway._map_mode_name = lambda: 'mapping'
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)
    completion = Future()

    result = gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)

    assert result is None
    assert completion.result()['error'] == (
        'selected map has no verified pose-graph bundle; save it again before extending'
    )
    assert gateway._map_extend_pending is None


def test_failed_deserialization_is_reported_without_clearing_home_state(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)

    service_future.set_exception(RuntimeError('service transport failed'))

    assert '/deserialize_map failed' in completion.result()['error']
    assert gateway._map_extend_status == 'failed'
    assert not gateway._home_requires_revalidation
    assert gateway._map_extend_lockout
    assert 'restart Mapping' in gateway._map_extend_error(NOW)


def test_ambiguous_extend_timeout_keeps_mapping_locked(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)

    gateway._supervise_map_extend(NOW + 21.0)

    assert 'restart Mapping' in completion.result()['error']
    assert gateway._map_extend_lockout
    assert gateway._map_extend_status == 'failed'
    assert 'outcome is unknown' in gateway._map_extend_error(NOW)


def test_failed_first_scan_alignment_allows_corrected_pose_retry(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)
    service_future.set_result(SimpleNamespace())
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 3
    gateway._slam_graph_nodes = [
        {'id': 0, 'x': 0.1, 'y': 0.2},
        {'id': 1, 'x': 1.0, 'y': 0.2},
        {'id': 2, 'x': 1.5, 'y': 0.2},
    ]
    gateway._slam_graph_edges = [
        {'x1': 0.1, 'y1': 0.2, 'x2': 1.0, 'y2': 0.2},
        {'x1': 1.0, 'y1': 0.2, 'x2': 1.5, 'y2': 0.2},
    ]
    gateway._slam_graph_updated_at = NOW
    gateway._maybe_finish_map_extend(5)
    gateway._supervise_map_extend(NOW + 21.0)

    assert 'correct the starting pose, and retry' in completion.result()['error']
    assert gateway._map_extend_status == 'failed'
    assert not gateway._map_extend_lockout
    assert gateway._map_extend_error(NOW) is None


def test_first_scan_cannot_confirm_restoration_without_saved_graph_nodes(
    gateway, tmp_path,
):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    gateway._map_mode_name = lambda: 'mapping'
    service_future = Future()
    gateway._deserialize_map_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _request: service_future,
    )
    completion = Future()
    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)
    service_future.set_result(SimpleNamespace())
    pending = gateway._map_extend_pending
    gateway._last_seen['scan'] = NOW
    gateway._last_seen['map_to_base'] = NOW
    gateway._scan_receipt = 1
    gateway._scan_stamp_ns = 100_000_000_001
    pending['first_scan_stamp_ns'] = 100_000_000_001
    gateway._slam_pose = {'x': 0.45, 'y': 0.45, 'yaw': 0.0}
    gateway._slam_pose_stamp_ns = 100_000_000_001
    gateway._map_base_stamp_ns = 100_000_000_001
    gateway._slam_graph_receipt = 1
    gateway._slam_graph_node_count = 1
    gateway._slam_graph_nodes = [
        {'id': 0, 'x': 0.1, 'y': 0.2},
    ]
    gateway._slam_graph_updated_at = NOW

    gateway._maybe_finish_map_extend(5)

    assert not completion.done()
    gateway._supervise_map_extend(NOW + 21.0)
    assert 'did not confirm the selected saved pose graph' in completion.result()['error']
    assert gateway._map_extend_lockout


def test_missing_pose_graph_is_rejected_before_service_call(gateway, tmp_path):
    _write_verified_bundle(tmp_path)
    _select_preview(gateway, tmp_path)
    (tmp_path / 'office.posegraph').unlink()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._deserialize_map_client = SimpleNamespace(service_is_ready=lambda: True)
    completion = Future()

    gateway._extend_saved_map({
        'name': 'office.yaml', 'map_id': gateway._map_preview_map_id,
        'x': 0.45, 'y': 0.45, 'yaw': 0.0,
    }, completion)

    assert 'verified pose-graph bundle' in completion.result()['error']
    assert gateway._map_extend_pending is None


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
