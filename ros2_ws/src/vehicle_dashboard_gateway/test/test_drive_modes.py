"""Exercise gateway callbacks without ROS imports or a running ROS graph.

Load the actual node class with its imports omitted; supply only the message and
service boundaries used by these callbacks. ROS integration remains covered by
test_drive_state.py and the colcon suite.
"""

import ast
from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass
import json
import math
from pathlib import Path
import runpy
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.navigation import NavigationLifecycle
from vehicle_dashboard_gateway.safety import ROBOT_ROS_MAX_AGE, RosFreshnessGate, TeleopSafety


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
        'Node': object, 'Future': Future, 'json': json, 'math': math,
        'time': SimpleNamespace(
            monotonic=lambda: now[0], monotonic_ns=lambda: 123456789,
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


@pytest.fixture
def supervisor(gateway):
    """Connect the real return-home callbacks through fake ROS action boundaries."""
    package = SOURCE.parents[2] / 'vehicle_robot_link/vehicle_robot_link'
    policy = runpy.run_path(str(package / 'return_home.py'))['ReturnHomePolicy']()
    readiness = runpy.run_path(str(package / 'navigation_readiness.py'))
    source = package / 'return_home_node.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    tree.body = [ast.parse('from __future__ import annotations').body[0]] + [
        item for item in tree.body if isinstance(item, ast.ClassDef)
        and item.name in {'_Goal', 'ReturnHomeNode'}
    ]

    def goal_request():
        return SimpleNamespace(pose=SimpleNamespace(
            header=SimpleNamespace(), pose=SimpleNamespace(
                position=SimpleNamespace(), orientation=SimpleNamespace(),
            ),
        ))

    scope = {
        '__name__': __name__, 'Node': object, 'Future': Future, 'dataclass': dataclass,
        'json': json, 'math': math,
        'DRIVE_STATE_FIELDS': readiness['DRIVE_STATE_FIELDS'],
        'usable_drive_status': readiness['usable_drive_status'],
        'time': SimpleNamespace(monotonic=lambda: gateway.now[0]),
        'Twist': lambda: (0.0, 0.0, 0.0),
        'NavigateToPose': SimpleNamespace(Goal=goal_request, Result=SimpleNamespace),
        'GoalStatus': SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6),
        'CancelResponse': SimpleNamespace(ACCEPT=True, REJECT=False),
    }
    exec(compile(ast.fix_missing_locations(tree), str(source), 'exec'), scope)
    node = scope['ReturnHomeNode'].__new__(scope['ReturnHomeNode'])
    sent, velocity = [], []

    def send(request, **_):
        acceptance = Future()
        sent.append((request, acceptance))
        return acceptance

    node.__dict__.update(
        _policy=policy, _goal=None, _drive={}, _drive_at=-math.inf,
        _present_until=-math.inf, _pose=lambda: {'x': 1.0, 'y': 2.0, 'yaw': 0.0},
        _downstream=SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send),
        _velocity=SimpleNamespace(publish=velocity.append),
        _disarm=SimpleNamespace(service_is_ready=lambda: False),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        get_logger=gateway.get_logger, sent=sent, velocity=velocity,
    )
    node._navigation_missing = lambda require_auto_locked: ()
    node._publish = lambda: gateway._on_return_home(SimpleNamespace(
        data=json.dumps(policy.state()),
    ))

    def stop(_):
        response = Future()
        gateway.stops.append(response)
        response.set_result(node._stop(None, SimpleNamespace()))
        return response

    gateway._navigation_stop.call_async = stop
    gateway._operator_sessions = SimpleNamespace(state=Mock(return_value={'owner_present': True}))
    gateway._operator_publisher = SimpleNamespace(publish=node._on_operator)
    gateway._publish_operator_presence()
    node._on_drive(SimpleNamespace(data=json.dumps(STATE)))
    assert command(gateway, 'set_drive_mode', mode='auto') == {}
    return node


def test_browser_loss_without_operator_goal_starts_l1_after_grace(gateway, supervisor):
    gateway._operator_sessions.state.return_value['owner_present'] = False
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
    for now in (12.0, 14.99):
        gateway.now[0] = supervisor._drive_at = now
        gateway._publish_operator_presence()
        assert not supervisor._policy.returning
    gateway.now[0] = supervisor._drive_at = 15.01
    gateway._publish_operator_presence()
    assert supervisor._policy.returning and supervisor._policy.reason == 'l1'
    assert len(supervisor.sent) == 1
    assert supervisor.sent[0][0].pose.pose.position.x == 1.0
    assert gateway.stops == [] and not gateway._stop_needed


@pytest.mark.parametrize('ack_after_grace', [False, True])
@pytest.mark.parametrize('late_acceptance', [False, True])
def test_browser_loss_starts_l1_across_operator_goal_cancel_races(
    gateway, supervisor, ack_after_grace, late_acceptance,
):
    """Cancel only the operator goal, even if its acceptance/ack arrives after fallback."""
    dashboard = SimpleNamespace(is_cancel_requested=False, abort=lambda: None)
    upstream_result, downstream_result, acceptance, completion = (
        Future(), Future(), Future(), Future()
    )
    cancel_requests, downstream_cancels = [], []

    def cancel():
        response = Future()
        cancel_requests.append(response)
        return response

    handle = SimpleNamespace(
        accepted=True, cancel_goal_async=cancel, get_result_async=lambda: upstream_result,
    )
    goal = SimpleNamespace(
        dashboard=dashboard, result=Future(), handle=None, cancel=False,
    )
    supervisor._send(goal, SimpleNamespace(operator_goal=True))
    gateway._navigation.begin_goal('operator-goal')
    gateway._motion_pending.add(acceptance)

    def accept():
        acceptance.set_result(handle)
        gateway._on_goal_response(acceptance, completion)
        supervisor.sent[0][1].set_result(SimpleNamespace(
            accepted=True, get_result_async=lambda: downstream_result,
            cancel_goal_async=lambda: downstream_cancels.append(True),
        ))

    def absent(now):
        gateway.now[0] = now
        gateway._operator_sessions.state.return_value['owner_present'] = False
        supervisor._drive_at = now  # Keep armed feedback fresh throughout the outage.
        gateway._publish_operator_presence()

    def acknowledge():
        assert len(cancel_requests) == 1
        assert supervisor._cancel_goal(dashboard)
        cancel_requests[0].set_result(SimpleNamespace(goals_canceling=[dashboard]))

    if not late_acceptance:
        accept()
    absent(10.0)
    assert gateway.drive_mode == 'manual' and gateway.auto[-1] is False
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
    if late_acceptance:
        accept()
        assert completion.result() == {'error': 'command superseded by Manual mode'}
    absent(12.0)
    if not ack_after_grace:
        acknowledge()
    absent(14.99)
    assert not supervisor._policy.returning
    absent(15.01)
    assert supervisor._policy.returning and supervisor._policy.reason == 'l1'
    if ack_after_grace:
        acknowledge()
    assert len(supervisor.sent) == 1  # Home waits for the operator goal to finish.
    assert downstream_cancels == [True]
    downstream_result.set_result(SimpleNamespace(status=5, result=None))
    upstream_result.set_result(SimpleNamespace(status=5))
    assert len(supervisor.sent) == 2
    assert supervisor.sent[1][0].pose.pose.position.x == 1.0
    assert supervisor._policy.returning and supervisor._policy.reason == 'l1'
    assert gateway.stops == [] and not gateway._stop_needed


@pytest.mark.parametrize('late_acceptance', [False, True])
def test_browser_loss_preserves_running_l2_but_explicit_stop_suppresses_retry(
    gateway, supervisor, late_acceptance,
):
    """The browser fallback preserves a home goal; explicit Stop still cancels it."""
    supervisor._policy.update(7.0, armed=True, present=True, loss=0.5)
    supervisor._drive['loss'] = 0.5
    supervisor._evaluate()
    assert supervisor._policy.returning and supervisor._policy.reason == 'l2'
    result, cancels = Future(), []
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: result,
                             cancel_goal_async=lambda: cancels.append(True))
    if not late_acceptance:
        supervisor.sent[0][1].set_result(handle)
    home_goal = supervisor._goal
    gateway._operator_sessions.state.return_value['owner_present'] = False
    gateway._publish_operator_presence()
    assert gateway.drive_mode == 'manual'
    assert supervisor._goal is home_goal and not home_goal.cancel
    assert supervisor._policy.returning and cancels == []
    assert gateway.stops == []
    if late_acceptance:
        supervisor.sent[0][1].set_result(handle)
        assert not home_goal.cancel and cancels == []
    assert command(gateway, 'soft_stop') == {}
    assert not supervisor._policy.returning and supervisor._policy.reason == 'cancel'
    assert home_goal.cancel and cancels == [True]
    result.set_result(SimpleNamespace(status=5, result=None))
    for now in (11.0, 16.1, 22.0):
        gateway.now[0] = supervisor._drive_at = now
        gateway._publish_operator_presence()
    assert not supervisor._policy.returning and len(supervisor.sent) == 1


def test_leaving_auto_in_simulation_cancels_operator_goals_but_not_return_home(gateway):
    """Only browser-started motion is superseded; a pending return home survives."""
    gateway._mode = 'simulation'
    gateway.drive_mode = 'auto'
    operator, home = Future(), Future()
    gateway._motion_pending.update({operator, home})
    gateway._return_start = home
    gateway._change_drive_mode('manual')
    assert gateway.drive_mode == 'manual'
    assert gateway._mode_canceled_goals == {operator}
    assert gateway.velocity[-1] == (0.0, 0.0, 0.0)
