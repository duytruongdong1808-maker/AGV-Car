"""Verify drive state freshness, operator presence and Trigger command routing."""

from concurrent.futures import Future
import json
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.safety import ROBOT_ROS_MAX_AGE, RosFreshnessGate, TeleopSafety


STATE = {
    'version': 3,
    'linked': True,
    'armed': False,
    'motion_enabled': False,
    'auto_locked': False,
    'lease_age_ms': 14,
    'stop_reason': 'not_armed',
    'rtt_ms_p95': None,
    'loss': 0.1,
    'state_age_s': 0.02,
    'boot_id': 12,
    'control_source': 'rviz',
    'ps4_receiver_ready': False,
    'ps4_connected': False,
    'ps4_active': False,
}


def test_drive_state_web_message_uses_contract_and_expires():
    """Relay the exact v3 drive payload through the one-second boundary."""
    cache = DriveStateCache()
    absent = {'type': 'drive_state', 'payload': None}
    assert cache.message(4.0) == absent
    assert cache.update(json.dumps(STATE), 4.0)
    assert cache.linked
    assert cache.message(5.0) == {
        'type': 'drive_state', 'payload': STATE,
    }
    for malformed in ('{', '{}', json.dumps(dict(STATE, linked=1)),
                      json.dumps(dict(STATE, version=1)),
                      json.dumps(dict(STATE, auto_locked=1)),
                      json.dumps(dict(STATE, loss=float('nan')))):
        assert not cache.update(malformed, 4.9)
    assert cache.message(5.001) == absent
    unlinked = dict(STATE, linked=False, lease_age_ms=None)
    unlinked.update(armed=None, motion_enabled=None, auto_locked=None)
    assert cache.update(json.dumps(unlinked), 6)
    assert not cache.linked
    assert not cache.armed(6)
    assert cache.message(6)['payload'] == unlinked
    assert not cache.update(json.dumps(dict(STATE, armed=None)), 7)


def test_robot_and_simulation_require_different_drive_inputs():
    """Keep controller readiness in simulation and require a fresh drive link in robot mode."""
    sim = RosFreshnessGate()
    gate = RosFreshnessGate(ROBOT_ROS_MAX_AGE)
    safety = TeleopSafety(gate=gate)
    freshness = {'odom': 1.0, 'map_to_base': 1.0, 'controller': 1.0, 'scan': 1.0}
    assert sim.ready(1.0, freshness)
    assert gate.missing(1.0, freshness) == ('drive_state',)
    freshness.pop('controller')
    freshness['drive_state'] = 0.0
    assert sim.missing(1.0, freshness) == ('controller',)
    assert safety.heartbeat(1.0, (0.1, 0.0, 0.0), True, freshness) == ()
    assert safety.poll(1.001, freshness) == (0.0, 0.0, 0.0)
    assert gate.missing(1.001, freshness) == ('drive_state',)



@pytest.fixture
def gateway():
    """Bind the ROS callbacks to test doubles without spinning an executor."""
    pytest.importorskip('rclpy')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    messages = []
    node = SimpleNamespace(
        _mode='robot',
        drive_mode='manual', _drive_boot_id=None, _mode_canceled_goals=set(),
        _lock=Lock(),
        _last_seen={},
        _drive_state=DriveStateCache(),
        _last_operator_at=float('-inf'),
        _drive_control=None,
        _motion_pending=set(), _goal_handle=None,
        _current_nav_attempt=None, _nav_diagnostics=[],
        _stop_needed=False, _stop_response=None, _stop_sent_at=float('-inf'),
        _navigation_stop=SimpleNamespace(service_is_ready=lambda: False),
        _teleop=TeleopSafety(),
        _velocity_publisher=SimpleNamespace(publish=messages.append),
        _twist=lambda vector: vector,
        _operator_sessions=SimpleNamespace(state=Mock(return_value={'owner_present': False})),
        _operator_publisher=SimpleNamespace(publish=messages.append),
        _drive_auto_publisher=SimpleNamespace(publish=messages.append),
        messages=messages,
    )
    for name in (
        '_on_drive_state', '_operator_present',
        '_publish_operator_presence', '_handle_command',
        '_request_service', '_on_service_response', '_motion_response', '_stop_robot_motion',
        '_request_navigation_stop', '_on_navigation_stop',
        '_record_nav_diagnostic', '_flush_nav_diagnostics',
        '_should_poll_lidar',
        '_change_drive_mode', '_reset_drive_mode_if_needed',
        '_invalidate_mission',
    ):
        setattr(node, name, getattr(DashboardGateway, name).__get__(node))
    return node


def test_state_callback_clears_readiness_immediately_when_unlinked(gateway):
    """Update link readiness only for valid, linked samples."""
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(STATE)))
    assert 'drive_state' in gateway._last_seen
    gateway._on_drive_state(SimpleNamespace(data='{}'))
    assert 'drive_state' in gateway._last_seen
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, linked=False))))
    assert 'drive_state' not in gateway._last_seen


def test_presence_callback_publishes_current_client_presence(gateway):
    """Publish the latest authenticated connection state on each tick."""
    for connected in (False, True, False):
        gateway._operator_sessions.state.return_value['owner_present'] = connected
        gateway._publish_operator_presence()
    assert [message.data for message in gateway.messages] == [False, True, False]


def test_lidar_survives_disconnect_grace_only_while_armed(gateway, monkeypatch):
    from vehicle_dashboard_gateway import gateway as gateway_module

    now = 100.0
    monkeypatch.setattr(gateway_module.time, 'monotonic', lambda: now)
    gateway._operator_sessions.state.return_value['owner_present'] = True
    gateway._publish_operator_presence()
    gateway._operator_sessions.state.return_value['owner_present'] = False
    assert not gateway._should_poll_lidar()
    now = 105.5
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, armed=True))))
    assert gateway._should_poll_lidar()
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, armed=False))))
    assert not gateway._should_poll_lidar()
    now = 107.0
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, armed=True))))
    assert not gateway._should_poll_lidar()


@pytest.mark.parametrize('kind, armed', [('drive_arm', True), ('drive_disarm', False)])
def test_drive_requests_use_one_ordered_service(gateway, kind, armed):
    """Arm and disarm share the writer while retaining their correlated results."""
    from std_srvs.srv import SetBool

    def request(completion):
        return gateway._handle_command({'type': kind, 'requestId': 'drive-1'}, completion)

    service_response = Future()
    requests = []

    def call_async(message):
        requests.append(message)
        return service_response

    gateway._drive_control = SimpleNamespace(
        srv_name='/robot/drive/set_armed', service_is_ready=lambda: True, call_async=call_async,
    )
    completion = Future()
    assert request(completion) is None
    assert not completion.done()
    assert isinstance(requests[0], SetBool.Request)
    assert requests[0].data is armed
    success = not armed
    service_response.set_result(SetBool.Response(success=success, message='interlock'))
    assert completion.result() == ({} if success else {'error': 'interlock'})

    gateway._drive_control.service_is_ready = lambda: False
    assert '/robot/drive/set_armed' in request(Future())['error']
    gateway._mode = 'simulation'
    assert 'real robot' in request(Future())['error']


def test_stop_holds_zero_until_a_late_motion_request_is_canceled(gateway):
    from std_srvs.srv import Trigger

    returning = Future()
    stops = []

    def stop(_):
        stopped = Future()
        stops.append(stopped)
        return stopped

    gateway._navigation_stop = SimpleNamespace(service_is_ready=lambda: True, call_async=stop)
    gateway._motion_pending.add(returning)
    assert gateway._handle_command({'type': 'soft_stop', 'requestId': 'stop'}, Future()) == {}
    assert gateway.messages[-1] == (0.0, 0.0, 0.0)
    assert len(stops) == 1
    stops[0].set_result(Trigger.Response(success=True))
    assert gateway._stop_needed
    assert gateway._motion_response(returning)
    assert len(stops) == 2 and gateway._stop_needed
    stops[1].set_result(Trigger.Response(success=True))
    assert not gateway._stop_needed


def test_stop_stays_latched_if_navigation_is_active_and_service_is_unready(gateway):
    from std_srvs.srv import Trigger

    gateway._goal_handle = object()
    assert gateway._handle_command({'type': 'soft_stop', 'requestId': 'stop'}, Future()) == {}
    assert gateway._stop_needed
    completion = Future()
    gateway._navigation_stop.service_is_ready = lambda: True
    gateway._navigation_stop.call_async = lambda _: completion
    gateway._request_navigation_stop()
    assert gateway._stop_response is completion
    completion.set_result(Trigger.Response(success=True))
    assert not gateway._stop_needed
