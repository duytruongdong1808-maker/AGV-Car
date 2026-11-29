"""Gateway authorization and motion-gating tests for runtime mode changes."""

import ast
from concurrent.futures import Future
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'


@pytest.fixture
def gateway():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    tree.body = [ast.parse('from __future__ import annotations').body[0]] + [
        item for item in tree.body
        if isinstance(item, ast.ClassDef) and item.name == 'DashboardGateway'
    ]
    scope = {
        'Node': object,
        'Future': Future,
        'json': json,
        'math': math,
        'Path': Path,
        'time': SimpleNamespace(monotonic=lambda: 100.0),
        'RUNTIME_MODE_STOP_TIMEOUT_S': 5.0,
        'RUNTIME_MODE_DISARM_TIMEOUT_S': 3.0,
        'EXPLORATION_MAP_MAX_AGE': 3.0,
        'EXPLORATION_SCAN_MAX_AGE': 1.5,
        'EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS': 100_000_000,
        'ROBOT_ROS_MAX_AGE': 1.0,
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    node = scope['DashboardGateway'].__new__(scope['DashboardGateway'])
    node._test_scope = scope
    node.__dict__.update(
        _mode='simulation',
        drive_mode='manual',
        _runtime_mode_enabled=False,
        _runtime_mode_supervisor=None,
        _runtime_mode_status='ready',
        _runtime_mode_reason=None,
        _runtime_mode_transition=None,
        _map_load_pending=None,
        _map_preview_pending=None,
        _map_extend_pending=None,
        _map_extend_lockout=False,
        _exploration=None,
        _stop_needed=False,
        _maps_directory='/maps',
        _map_preview_loaded_name=None,
        _map_preview_map_id=None,
        _map_preview_status='not_requested',
        _map_save_pending=None,
        _runtime_topology_readiness_timeout=60.0,
        _lock=threading.Lock(),
    )
    return node


def test_runtime_switch_is_unavailable_on_legacy_topology(gateway):
    result = gateway._switch_runtime_mode(
        {'type': 'switch_map_mode', 'mode': 'mapping'}, Future(),
    )

    assert result == {
        'error': 'runtime mode switching is unavailable; start the Control Center topology',
    }


def test_localization_switch_requires_the_selected_preview_identity(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_status = 'ready'
    gateway._map_preview_loaded_name = 'hall.yaml'
    gateway._map_preview_map_id = '00000000-0000-0000-0000-000000000001'

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'localization', 'name': 'office.yaml',
        'map_id': '00000000-0000-0000-0000-000000000001',
        'x': 0.0, 'y': 0.0, 'yaw': 0.0,
    }, Future())

    assert result == {
        'error': 'preview the selected map before switching to Localization',
    }


def test_motion_commands_are_blocked_while_runtime_topology_is_not_ready(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'starting'
    gateway._runtime_mode_reason = 'waiting for active Nav2 servers'
    gateway._handle_command = getattr(type(gateway), '_handle_command').__get__(gateway)

    result = gateway._handle_command(
        {'type': 'drive_arm'}, Future(),
    )

    assert result == {'error': 'runtime topology is not ready: waiting for active Nav2 servers'}


def test_motion_commands_are_blocked_after_runtime_topology_fault(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'fault'
    gateway._runtime_mode_reason = 'runtime topology did not stop'
    gateway._handle_command = getattr(type(gateway), '_handle_command').__get__(gateway)

    result = gateway._handle_command({'type': 'navigate_goal'}, Future())

    assert result == {'error': 'runtime topology is not ready: runtime topology did not stop'}


def test_localization_switch_revalidates_map_bundle_pose_and_starts_safe_transition(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_status = 'ready'
    gateway._map_preview_loaded_name = 'hall.yaml'
    gateway._map_preview_map_id = '00000000-0000-0000-0000-000000000001'
    gateway._map_extend_pose_error = lambda _command: None
    gateway._test_scope['resolve_saved_map'] = lambda _directory, name: Path('/maps') / name
    gateway._test_scope['resolve_saved_map_bundle'] = lambda _directory, name: {
        'map_id': gateway._map_preview_map_id,
        'files': {'yaml': {'name': name}},
    }
    completion = Future()

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'localization', 'name': 'hall.yaml',
        'map_id': gateway._map_preview_map_id, 'x': 1.0, 'y': 2.0, 'yaw': -0.5,
    }, completion)

    assert result is None
    assert completion.running()
    assert gateway._runtime_mode_status == 'stopping'
    assert gateway._runtime_mode_transition['mode'] == 'localization'
    assert gateway._runtime_mode_transition['map_path'] == '/maps/hall.yaml'
    assert gateway._runtime_mode_transition['initial_pose'] == (1.0, 2.0, -0.5)


def test_localization_switch_rejects_changed_map_bundle_identity(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_status = 'ready'
    gateway._map_preview_loaded_name = 'hall.yaml'
    gateway._map_preview_map_id = '00000000-0000-0000-0000-000000000001'
    gateway._map_extend_pose_error = lambda _command: None
    gateway._test_scope['resolve_saved_map'] = lambda _directory, name: Path('/maps') / name
    gateway._test_scope['resolve_saved_map_bundle'] = lambda *_args: {
        'map_id': '00000000-0000-0000-0000-000000000002',
        'files': {'yaml': {'name': 'hall.yaml'}},
    }

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'localization', 'name': 'hall.yaml',
        'map_id': gateway._map_preview_map_id, 'x': 1.0, 'y': 2.0, 'yaw': -0.5,
    }, Future())

    assert result == {
        'error': 'saved map changed after preview; preview it again before switching',
    }


def test_localization_switch_rejects_pose_outside_validated_free_space(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_preview_status = 'ready'
    gateway._map_preview_loaded_name = 'hall.yaml'
    gateway._map_preview_map_id = '00000000-0000-0000-0000-000000000001'
    gateway._map_extend_pose_error = lambda _command: 'starting pose is not in free space'
    gateway._test_scope['resolve_saved_map'] = lambda _directory, name: Path('/maps') / name
    gateway._test_scope['resolve_saved_map_bundle'] = lambda _directory, name: {
        'map_id': gateway._map_preview_map_id,
        'files': {'yaml': {'name': name}},
    }

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'localization', 'name': 'hall.yaml',
        'map_id': gateway._map_preview_map_id, 'x': 50.0, 'y': 50.0, 'yaw': 0.0,
    }, Future())

    assert result == {'error': 'starting pose is not in free space'}


def test_mapping_restarts_after_unknown_extension_outcome(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._runtime_mode_current = 'mapping'
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_extend_lockout = True
    completion = Future()

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'mapping',
    }, completion)

    assert result is None
    assert gateway._runtime_mode_transition['clear_extend_lockout_on_ready'] is True


def test_localization_switch_is_blocked_after_unknown_extension_outcome(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_supervisor = object()
    gateway._runtime_mode_current = 'mapping'
    gateway._map_mode_name = lambda: 'mapping'
    gateway._map_extend_lockout = True

    result = gateway._switch_runtime_mode({
        'type': 'switch_map_mode', 'mode': 'localization',
    }, Future())

    assert result == {'error': 'restart Mapping to clear the uncertain extension state'}


def test_runtime_mode_stops_before_starting_replacement_topology(gateway):
    events = []
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_supervisor = object()
    gateway._runtime_mode_status = 'stopping'
    gateway._runtime_mode_reason = None
    gateway._runtime_mode_transition = gateway._new_runtime_mode_transition(
        'mapping', startup=True,
    )
    gateway._begin_runtime_mode_stop = lambda _transition: events.append('stop')
    gateway._runtime_mode_motion_settled = lambda _now: True
    gateway._start_runtime_topology_worker = lambda _transition, action: events.append(action)

    gateway._supervise_runtime_mode_transition(100.0)

    assert events == ['stop', 'launch']
    assert gateway._runtime_mode_transition['stage'] == 'launching'


def test_runtime_mode_marks_ready_after_all_readiness_gates_pass(gateway):
    marked = []
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_supervisor = SimpleNamespace(
        snapshot=lambda: {'state': 'starting', 'mode': 'mapping', 'reason': None},
        mark_ready=lambda mode: marked.append(mode) or True,
    )
    gateway._runtime_mode_status = 'starting'
    gateway._runtime_mode_current = None
    gateway._runtime_mode_reason = 'verifying Mapping readiness'
    gateway._runtime_mode_transition = {
        'mode': 'mapping', 'stage': 'ready', 'worker': None,
        'readiness_started_at': 99.0, 'baseline': {}, 'completion': None,
    }
    gateway._runtime_topology_readiness_timeout = 60.0
    gateway._runtime_mode_readiness_error = lambda _transition, _now: None

    gateway._supervise_runtime_mode_transition(100.0)

    assert marked == ['mapping']
    assert gateway._runtime_mode_current == 'mapping'
    assert gateway._runtime_mode_status == 'ready'
    assert gateway._runtime_mode_transition is None


def test_runtime_mode_child_exit_prevents_readiness_success(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'starting'
    gateway._runtime_mode_reason = None
    gateway._runtime_mode_transition = {
        'mode': 'mapping', 'stage': 'ready', 'worker': None,
        'readiness_started_at': 99.0, 'baseline': {}, 'completion': None,
        'failure': None,
    }
    gateway._runtime_mode_supervisor = SimpleNamespace(snapshot=lambda: {
        'state': 'fault', 'mode': 'mapping', 'reason': 'child exited',
    })
    cleanup = []
    gateway._start_runtime_topology_worker = lambda _transition, action: cleanup.append(action)

    gateway._supervise_runtime_mode_transition(100.0)

    assert gateway._runtime_mode_status == 'fault'
    assert gateway._runtime_mode_transition['stage'] == 'cleanup'
    assert cleanup == ['cleanup']


def test_runtime_mode_readiness_requires_exactly_one_map_to_odom_authority(gateway):
    gateway._map_mode_name = lambda: 'unknown'

    error = gateway._runtime_mode_readiness_error({
        'mode': 'mapping', 'baseline': {},
    }, 100.0)

    assert error == 'mapping is not the sole map-to-odom authority'


def test_runtime_mode_readiness_accepts_fresh_mapping_sensor_and_nav2_state(gateway):
    class Clock:
        @staticmethod
        def now():
            return SimpleNamespace(nanoseconds=100_000_000_000)

    gateway.get_clock = lambda: Clock()
    gateway._map_mode_name = lambda: 'mapping'
    gateway._last_seen = {
        'map': 100.0, 'scan': 100.0, 'odom': 100.0,
        'map_to_base': 100.0, 'controller': 100.0,
    }
    gateway._map_receipt = 1
    gateway._map_ros_stamp_ns = 100_000_000_000
    gateway._scan_receipt = 1
    gateway._map_base_stamp_ns = 1
    gateway._controller_active = True
    gateway._save_map_client = SimpleNamespace(service_is_ready=lambda: True)
    gateway._navigate = SimpleNamespace(server_is_ready=lambda: True)
    gateway._nav2_lifecycle_unready = lambda _now: []

    error = gateway._runtime_mode_readiness_error({
        'mode': 'mapping',
        'baseline': {
            'map_receipt': 0, 'map_stamp_ns': 99_000_000_000,
            'scan_receipt': 0, 'map_base_stamp_ns': 0, 'odom_at': 99.0,
        },
    }, 100.0)

    assert error is None


def test_runtime_mode_allows_operator_release_while_motion_is_interlocked(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'starting'

    assert gateway._runtime_mode_command_error('_operator_release') is None


def test_unexpected_topology_exit_latches_motion_fault(gateway):
    gateway._runtime_mode_enabled = True
    gateway._runtime_mode_status = 'ready'
    gateway._runtime_mode_reason = None
    gateway._runtime_mode_transition = None
    gateway._runtime_mode_supervisor = SimpleNamespace(snapshot=lambda: {
        'state': 'fault', 'mode': 'mapping', 'reason': 'launch child exited',
    })
    tripped = []
    gateway._trip_runtime_mode_fault = tripped.append

    gateway._supervise_runtime_mode_transition(100.0)

    assert gateway._runtime_mode_status == 'fault'
    assert gateway._runtime_mode_reason == 'launch child exited'
    assert tripped == ['launch child exited']
