"""Verify drive state freshness, operator presence and Trigger command routing."""

from concurrent.futures import Future
import json
from threading import Lock
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.safety import ROBOT_ROS_MAX_AGE, RosFreshnessGate, TeleopSafety


STATE = {
    'version': 1,
    'linked': True,
    'armed': False,
    'lease_age_ms': 14,
    'stop_reason': 'not_armed',
    'rtt_ms_p95': None,
    'loss': 0.1,
    'state_age_s': 0.02,
    'boot_id': 12,
}


def test_drive_state_web_message_uses_contract_and_expires():
    """Relay the robot payload with home defaults through the one-second boundary."""
    cache = DriveStateCache()
    absent = {'type': 'drive_state', 'payload': None}
    assert cache.message(4.0) == absent
    assert cache.update(json.dumps(STATE), 4.0)
    assert cache.linked
    assert cache.message(5.0) == {
        'type': 'drive_state', 'payload': dict(STATE, returning_home=False, home=None),
    }
    for malformed in ('{', '{}', json.dumps(dict(STATE, linked=1)),
                      json.dumps(dict(STATE, loss=float('nan')))):
        assert not cache.update(malformed, 4.9)
    assert cache.message(5.001) == absent
    unlinked = dict(STATE, linked=False, lease_age_ms=None)
    assert cache.update(json.dumps(unlinked), 6)
    assert not cache.linked
    assert cache.message(6)['payload'] == dict(unlinked, returning_home=False, home=None)


def test_robot_and_simulation_require_different_drive_inputs():
    """Keep controller readiness in simulation and require a fresh drive link in robot mode."""
    sim = RosFreshnessGate()
    gate = RosFreshnessGate(ROBOT_ROS_MAX_AGE)
    safety = TeleopSafety(gate=gate)
    freshness = {'odom': 1.0, 'map_to_base': 1.0, 'controller': 1.0}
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
    pytest.importorskip('slam_toolbox.srv')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    messages = []
    node = SimpleNamespace(
        _mode='robot',
        _lock=Lock(),
        _last_seen={},
        _drive_state=DriveStateCache(),
        _drive_services={},
        _web=SimpleNamespace(has_clients=False),
        _operator_publisher=SimpleNamespace(publish=messages.append),
        messages=messages,
    )
    for name in (
        '_on_drive_state', '_publish_operator_presence', '_handle_command',
        '_request_drive', '_on_drive_response',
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
        gateway._web.has_clients = connected
        gateway._publish_operator_presence()
    assert [message.data for message in gateway.messages] == [False, True, False]


@pytest.mark.parametrize('kind, action', [('drive_arm', 'arm'), ('drive_disarm', 'disarm')])
def test_drive_request_waits_for_the_matching_service(gateway, kind, action):
    """Propagate Trigger result and reject unavailable services and simulation calls."""
    from std_srvs.srv import Trigger

    def request(completion):
        return gateway._handle_command({'type': kind, 'requestId': 'drive-1'}, completion)

    service_response = Future()
    requests = []

    def call_async(message):
        requests.append(message)
        return service_response

    gateway._drive_services[kind] = SimpleNamespace(
        srv_name=f'/robot/drive/{action}', service_is_ready=lambda: True, call_async=call_async,
    )
    completion = Future()
    assert request(completion) is None
    assert not completion.done()
    assert isinstance(requests[0], Trigger.Request)
    success = kind == 'drive_disarm'
    service_response.set_result(Trigger.Response(success=success, message='interlock'))
    assert completion.result() == ({} if success else {'error': 'interlock'})

    gateway._drive_services[kind].service_is_ready = lambda: False
    assert f'/robot/drive/{action}' in request(Future())['error']
    gateway._mode = 'simulation'
    assert 'real robot' in request(Future())['error']
