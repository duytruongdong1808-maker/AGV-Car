"""Exercise gateway callbacks without ROS imports or a running ROS graph.

Load the actual node class with its imports omitted; supply only the message and
service boundaries used by these callbacks. ROS integration remains covered by
test_drive_state.py and the colcon suite.
"""

import ast
from collections import deque
from concurrent.futures import Future
import json
import math
from pathlib import Path
from threading import Lock
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.navigation import NavigationLifecycle
from vehicle_dashboard_gateway.safety import TeleopSafety


STATE = {
    'version': 2, 'linked': True, 'armed': True, 'auto_locked': True,
    'lease_age_ms': 0, 'stop_reason': 'none', 'rtt_ms_p95': None,
    'loss': 0.0, 'state_age_s': 0.0, 'boot_id': 12,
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
        'Node': object, 'Future': Future, 'json': json, 'math': math,
        'time': SimpleNamespace(monotonic=lambda: now[0]), 'Bool': SimpleNamespace,
        'Trigger': SimpleNamespace(Request=SimpleNamespace),
        'SetBool': SimpleNamespace(Request=SimpleNamespace),
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    node = scope['DashboardGateway'].__new__(scope['DashboardGateway'])
    velocity, auto, stops, disarms = [], [], [], []
    node.__dict__.update(
        _mode='robot', drive_mode='manual', _lock=Lock(), _commands=deque(),
        _drive_state=DriveStateCache(), _drive_boot_id=None, _last_seen={},
        _teleop=TeleopSafety(), _navigation=NavigationLifecycle(), _goal_handle=None,
        _motion_pending=set(), _mode_canceled_goals=set(), _return_start=None,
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


def test_auto_rejects_expired_feedback_and_return_home(gateway):
    gateway.now[0] += 1.001
    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'Auto mode needs a linked and armed drive',
    }
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(STATE)))
    gateway._drive_state.update_return_home(json.dumps({
        'version': 1, 'home': None, 'returning': True, 'reason': 'manual',
    }), gateway.now[0])
    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'return home is in progress',
    }
    gateway._drive_state._returning = False
    gateway._return_start = Future()
    assert command(gateway, 'set_drive_mode', mode='auto') == {
        'error': 'return home is in progress',
    }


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


def test_drive_state_reports_requested_mode_alongside_robot_lock(gateway):
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    state = gateway._extra_messages()[-1]['payload']
    assert state == dict(STATE, returning_home=False, home=None, drive_mode='auto')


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


@pytest.mark.parametrize('mode', ['manual', 'auto'])
def test_return_home_is_available_in_both_modes(gateway, mode):
    gateway.drive_mode = mode
    request = Future()
    gateway._home_services = {'return_home': SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda _: request,
    )}
    assert command(gateway, 'return_home') is None
    assert gateway._return_start is request


def test_simulation_mode_needs_no_drive_feedback_and_keeps_drive_state_absent(gateway):
    gateway._mode = 'simulation'
    gateway._drive_state = DriveStateCache()
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    assert gateway._extra_messages() == []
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
    gateway._web = SimpleNamespace(has_clients=True)
    gateway._operator_publisher = SimpleNamespace(publish=lambda msg: presence.append(msg.data))
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'auto'
    gateway._web.has_clients = False
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'manual'
    assert gateway.auto[-1] is False
    assert presence == [True, False]
