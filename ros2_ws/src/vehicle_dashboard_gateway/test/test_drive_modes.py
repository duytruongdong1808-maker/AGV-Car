"""Exercise gateway callbacks without ROS imports or a running ROS graph.

Load the actual node class with its imports omitted; supply only the message and
service boundaries used by these callbacks. ROS integration remains covered by
test_drive_state.py and the colcon suite.
"""

import ast
from collections import deque
from concurrent.futures import Future
import copy
import json
import math
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.navigation import NavigationLifecycle
from vehicle_dashboard_gateway.safety import ROBOT_ROS_MAX_AGE, RosFreshnessGate, TeleopSafety
from vehicle_robot_link.navigation_readiness import SINGLE_GOAL_NODES


STATE = {
    'version': 3, 'linked': True, 'armed': True, 'motion_enabled': True, 'auto_locked': True,
    'lease_age_ms': 0, 'stop_reason': 'none', 'rtt_ms_p95': None,
    'loss': 0.0, 'state_age_s': 0.0, 'boot_id': 12, 'control_source': 'rviz',
    'ps4_receiver_ready': False, 'ps4_connected': False, 'ps4_active': False,
}
SOURCE = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'


@pytest.fixture
def gateway():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    tree.body = [ast.parse('from __future__ import annotations').body[0]] + [
        item for item in tree.body if isinstance(item, ast.ClassDef)
        and item.name == 'DashboardGateway'
    ]
    now = [10.0]
    scope = {
        'Node': object, 'Future': Future, 'json': json, 'math': math, 'copy': copy,
        'SINGLE_GOAL_NODES': SINGLE_GOAL_NODES,
        'time': SimpleNamespace(
            monotonic=lambda: now[0], monotonic_ns=lambda: 123456789,
            time=lambda: now[0],
        ), 'Bool': SimpleNamespace,
        'Trigger': SimpleNamespace(Request=SimpleNamespace),
        'SetBool': SimpleNamespace(Request=SimpleNamespace),
        'GoalStatus': SimpleNamespace(
            STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6,
        ),
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    node = scope['DashboardGateway'].__new__(scope['DashboardGateway'])
    velocity, auto, stops, disarms = [], [], [], []
    node.__dict__.update(
        _mode='robot', drive_mode='manual', _lock=Lock(), _commands=deque(),
        _drive_state=DriveStateCache(), _drive_boot_id=None,
        _last_seen={'scan': now[0]},
        _teleop=TeleopSafety(gate=RosFreshnessGate(ROBOT_ROS_MAX_AGE)),
        _navigation=NavigationLifecycle(), _goal_handle=None,
        _current_nav_attempt=None, _nav_diagnostics=[],
        _motion_pending=set(), _mode_canceled_goals=set(),
        _stop_needed=False, _stop_response=None, _stop_sent_at=-math.inf,
        _drive_auto_publisher=SimpleNamespace(publish=lambda msg: auto.append(msg.data)),
        _velocity_publisher=SimpleNamespace(publish=velocity.append), _twist=lambda v: v,
        _navigation_stop=SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda _: stops.append(Future()) or stops[-1],
        ),
        _drive_control=SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda req: disarms.append(req.data) or Future(),
        ),
        _lidar_link=None, _hardware_status=SimpleNamespace(message=lambda _: {}),
        get_logger=lambda: SimpleNamespace(error=lambda _: None, warning=lambda _: None),
        now=now, velocity=velocity, auto=auto, stops=stops, disarms=disarms,
    )
    node._on_drive_state(SimpleNamespace(data=json.dumps(STATE)))
    return node


@pytest.fixture
def operator_snapshot(gateway, monkeypatch):
    # Populate only the dependencies needed when reading the published state.
    def snapshot():
        with monkeypatch.context() as patch:
            for name, value in {
                '_hardware_status': SimpleNamespace(message=lambda _: {'payload': None}),
                '_map': {'width': 0, 'height': 0, 'data': []},
                '_map_revision': 0,
                '_lidar': {},
                '_pose': {},
                '_velocity': {},
                '_controller_active': False,
                '_nav2_lifecycle_clients': {},
                '_mission': SimpleNamespace(snapshot=dict),
                '_operator_sessions': SimpleNamespace(state=lambda **_: {}),
            }.items():
                patch.setattr(gateway, name, value, raising=False)
            return gateway.snapshot()

    return snapshot


def command(gateway, kind, **values):
    return gateway._handle_command({'type': kind, 'requestId': 'mode-test', **values}, Future())


@pytest.mark.parametrize('mode', ['robot', 'simulation'])
def test_gates_use_exact_errors_even_while_stopping(gateway, mode):
    gateway._mode = mode
    gateway._stop_needed = True
    assert command(gateway, 'navigate_goal') == {'error': 'navigation goals need Auto mode'}
    gateway.drive_mode = 'auto'
    assert command(gateway, 'teleop_heartbeat') == {
        'error': 'teleop is disabled in Auto mode',
    }


@pytest.mark.parametrize('changes', [
    {'linked': False}, {'armed': False}, {'stop_reason': 'session_replaced'},
])
def test_auto_requires_live_armed_link(gateway, changes):
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, **changes))))
    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'Auto mode needs a linked and armed drive',
    }
    assert gateway.drive_mode == 'manual'
    assert True not in gateway.auto


def test_robot_auto_mode_requires_fresh_lidar(gateway):
    gateway._last_seen.pop('scan')

    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'Auto mode needs fresh LiDAR data',
    }
    assert gateway.drive_mode == 'manual' and True not in gateway.auto


def test_active_auto_returns_to_manual_when_lidar_becomes_stale(gateway):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway._last_seen.pop('scan')

    gateway._control_tick()

    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)


def test_dashboard_teleop_stops_when_lidar_becomes_stale(gateway):
    gateway._last_seen.update({
        'odom': gateway.now[0], 'map_to_base': gateway.now[0],
        'drive_state': gateway.now[0],
    })
    gateway._teleop.watchdog.heartbeat(
        gateway.now[0], (0.2, 0.0, 0.0), True,
    )
    gateway._last_seen.pop('scan')

    gateway._control_tick()

    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
    assert not gateway._teleop.watchdog.active


def test_auto_rejects_expired_feedback_and_accepts_fresh_inputs(gateway):
    gateway.now[0] += 1.001
    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'Auto mode needs a linked and armed drive',
    }
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(STATE)))
    gateway._last_seen['scan'] = gateway.now[0]
    assert command(gateway, 'set_drive_mode', mode='auto') == {}


def test_switch_stops_teleop_and_manual_cancels_navigation_without_disarming(gateway):
    gateway._teleop.watchdog.heartbeat(10.0, (0.2, 0, 0), True)
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    assert gateway.drive_mode == 'auto' and gateway.auto[-1] is True
    assert not gateway._teleop.watchdog.active
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
    assert command(gateway, 'set_drive_mode', mode='manual') == {}
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert len(gateway.stops) == 1
    assert gateway.disarms == []
    assert gateway._drive_state.armed(10.0)


@pytest.mark.parametrize('changes', [
    {'linked': False}, {'armed': False}, {'armed': False, 'stop_reason': 'ps4_estop'},
    {'stop_reason': 'session_replaced'}, {'boot_id': 13},
])
def test_feedback_falls_back_to_manual_and_cancels_goal(gateway, changes):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, **changes))))
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert len(gateway.stops) == 1
    assert gateway.disarms == []


def test_control_tick_falls_back_when_feedback_disappears(gateway):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway.now[0] += 1.001
    gateway._control_tick()
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)


def test_drive_state_reports_requested_mode_alongside_robot_lock(gateway, operator_snapshot):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    state = operator_snapshot()
    assert state['drive_mode'] == 'auto'
    assert state['drive_status'] == STATE


def test_disarm_clears_mode_before_service_reply(gateway):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    assert command(gateway, 'drive_disarm') is None
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert gateway.disarms == [False]


@pytest.mark.parametrize('mode', ['robot', 'simulation'])
def test_stop_has_priority_over_buffered_auto_request(gateway, mode):
    gateway._mode = mode
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    auto_request, stop = Future(), Future()
    gateway._commands.extend([
        ({'type': 'set_drive_mode', 'mode': 'auto', 'requestId': 'old'}, auto_request),
        ({'type': 'soft_stop', 'requestId': 'stop'}, stop),
    ])
    gateway._control_tick()
    assert stop.result() == {}
    assert 'error' in auto_request.result()
    assert gateway.drive_mode == 'manual'


def test_simulation_mode_needs_no_drive_feedback_and_keeps_drive_state_absent(
    gateway, operator_snapshot,
):
    gateway._mode = 'simulation'
    gateway._drive_state = DriveStateCache()
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    assert operator_snapshot()['drive_status'] is None
    gateway._control_tick()
    assert gateway.drive_mode == 'auto'
    assert command(gateway, 'set_drive_mode', mode='manual') == {}
    assert gateway.stops == [] and gateway.disarms == []


@pytest.mark.parametrize('late', [False, True])
def test_simulation_manual_cancels_active_and_late_accepted_goals(gateway, late):
    gateway._mode = 'simulation'
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway._navigation.begin_goal('goal')
    acceptance, result, cancel = Future(), Future(), Future()
    canceled = []
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: canceled.append(True) or cancel,
    )
    gateway._motion_pending.add(acceptance)
    if not late:
        gateway._goal_handle = handle
        gateway._navigation.goal_response(True)
        gateway._motion_pending.remove(acceptance)
    assert command(gateway, 'set_drive_mode', mode='manual') == {}
    if late:
        # A new Auto request must not revive a goal canceled by the earlier switch.
        assert command(gateway, 'set_drive_mode', mode='auto') == {}
        acceptance.set_result(handle)
        completion = Future()
        gateway._on_goal_response(acceptance, completion)
        assert 'error' in completion.result()
    assert canceled == [True]


def test_last_dashboard_leaving_returns_to_manual(gateway):
    presence = []
    gateway._operator_sessions = SimpleNamespace(state=Mock(return_value={'owner_present': True}))
    gateway._operator_publisher = SimpleNamespace(publish=lambda msg: presence.append(msg.data))
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'auto'
    gateway._operator_sessions.state.return_value['owner_present'] = False
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'manual'
    assert gateway.auto[-1] is False
    assert presence == [True, False]


def test_leaving_auto_in_simulation_cancels_all_pending_operator_goals(gateway):
    gateway._mode = 'simulation'
    gateway.drive_mode = 'auto'
    pending_goals = {Future(), Future()}
    gateway._motion_pending.update(pending_goals)
    gateway._change_drive_mode('manual')
    assert gateway.drive_mode == 'manual'
    assert gateway._mode_canceled_goals == pending_goals
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
