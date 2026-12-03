"""Verify drive state freshness, operator presence and Trigger command routing."""

from concurrent.futures import Future
import json
from threading import Lock
import time
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.manual_clearance import ManualClearanceGuard
from vehicle_dashboard_gateway.operator_session import OperatorSession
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
                      json.dumps(dict(STATE, version=1)),
                      json.dumps(dict(STATE, auto_locked=1)),
                      json.dumps(dict(STATE, loss=float('nan')))):
        assert not cache.update(malformed, 4.9)
    assert cache.message(5.001) == absent
    unlinked = dict(STATE, linked=False, lease_age_ms=None)
    assert cache.update(json.dumps(unlinked), 6)
    assert not cache.linked
    assert cache.message(6)['payload'] == dict(unlinked, returning_home=False, home=None)


@pytest.mark.parametrize('control_source', [[], {}])
def test_drive_state_rejects_non_string_control_source_without_raising(control_source):
    cache = DriveStateCache()
    assert not cache.update(json.dumps(dict(STATE, control_source=control_source)), 4.0)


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


def test_drive_state_merges_supervisor_state_without_changing_drive_expiry():
    cache = DriveStateCache()
    home = {'x': 1.0, 'y': -2.0, 'yaw': 0.5}
    assert cache.update(json.dumps(STATE), 4.0)
    assert cache.update_return_home(json.dumps({
        'version': 1, 'home': home, 'returning': True, 'reason': 'l2',
    }), 4.0)
    assert cache.message(4.5)['payload'] == dict(STATE, returning_home=True, home=home)
    assert not cache.update_return_home('{"version":1}', 4.9)
    assert cache.message(5.0)['payload']['home'] == home
    assert cache.message(5.01)['payload'] is None
    assert not cache.returning_home(5.51)
    assert cache.update(json.dumps(STATE), 6.0)
    assert cache.message(6.0)['payload']['home'] is None


@pytest.fixture
def gateway():
    """Bind the ROS callbacks to test doubles without spinning an executor."""
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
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
        _home_services={},
        _home_requires_revalidation=False,
        _map_catalog_cache_at=float('-inf'),
        _motion_pending=set(), _return_start=None, _goal_handle=None,
        _stop_needed=False, _stop_response=None, _stop_sent_at=float('-inf'),
        _navigation_stop=SimpleNamespace(service_is_ready=lambda: False),
        _teleop=TeleopSafety(),
        _velocity_publisher=SimpleNamespace(publish=messages.append),
        _twist=lambda vector: vector,
        _web=SimpleNamespace(has_clients=False),
        _operator_publisher=SimpleNamespace(publish=messages.append),
        _drive_auto_publisher=SimpleNamespace(publish=messages.append),
        messages=messages,
    )
    for name in (
        '_on_drive_state', '_on_return_home', '_operator_present', '_rviz_autonomy_snapshot',
        '_publish_operator_presence', '_handle_command', '_runtime_mode_command_error',
        '_on_set_home_completed',
        '_request_service', '_on_service_response', '_motion_response', '_stop_robot_motion',
        '_request_navigation_stop', '_on_navigation_stop',
        '_should_poll_lidar',
        '_change_drive_mode', '_reset_drive_mode_if_needed',
        '_invalidate_mission', '_invalidate_exploration',
        '_cancel_pending_exploration_start', '_cancel_auto_return_home',
    ):
        setattr(node, name, getattr(DashboardGateway, name).__get__(node))
    return node


def test_rviz_operator_command_sets_and_publishes_manual_clearance_state(gateway):
    from collections import deque
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    gateway._manual_clearance = ManualClearanceGuard(0.293, 0.181)
    gateway._operator_sessions = OperatorSession()
    gateway._commands = deque()
    gateway._source_switch = None
    gateway._map = {'width': 1, 'height': 1, 'data': [0]}
    gateway._map_revision = 0
    gateway._lidar = []
    gateway._pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    gateway._velocity = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
    gateway._controller_active = False
    gateway._localization_active = False
    gateway._navigation = SimpleNamespace(snapshot=lambda: {})
    gateway._mission = SimpleNamespace(snapshot=lambda: {})
    gateway._exploration = SimpleNamespace(
        can_start=False, snapshot=lambda **_kwargs: {},
    )
    gateway._hardware_status = SimpleNamespace(message=lambda _now: {'payload': None})
    gateway._last_source_switch_result = {'status': 'confirmed', 'reason': ''}
    gateway._publish_operator_reply = lambda *_args: None
    for name in (
        '_on_operator_command', '_submit_operator_command', '_set_manual_clearance',
        '_control_source_snapshot', 'snapshot',
    ):
        setattr(gateway, name, getattr(DashboardGateway, name).__get__(gateway))
    gateway.dispatch = DashboardGateway.dispatch.__get__(gateway)

    now = time.monotonic()
    assert gateway._drive_state.update(
        json.dumps(dict(STATE, armed=True, control_source='rviz')), now,
    )
    assert gateway._manual_clearance.update_scan(
        ((2.0, 0.0),), now, transform_valid=True,
    )
    owner_id = 'rviz-test'
    lease_id = gateway._operator_sessions.claim(owner_id)['lease_id']
    request = SimpleNamespace(
        client_id=owner_id, lease_id=lease_id,
        command_json=json.dumps({
            'type': 'set_manual_clearance', 'requestId': 'clearance-1',
            'clearance_m': 0.60,
        }),
    )
    response = SimpleNamespace(accepted=False, reason='')
    gateway._on_operator_command(request, response)
    assert response.accepted

    command, completion = gateway._commands.popleft()
    assert command['_operator_client_id'] == owner_id
    assert command['_operator_lease_id'] == lease_id
    result = gateway._handle_command(command, completion)
    assert result == {}
    completion.set_result(result)
    assert gateway.snapshot()['manual_clearance']['selected_m'] == pytest.approx(0.60)

    request.command_json = json.dumps({
        'type': 'set_manual_clearance', 'requestId': 'clearance-2',
        'clearance_m': 0.55,
    })
    queued_response = SimpleNamespace(accepted=False, reason='')
    gateway._on_operator_command(request, queued_response)
    assert queued_response.accepted
    assert gateway._operator_sessions.begin_release(owner_id, lease_id)
    queued_command, queued_completion = gateway._commands.popleft()
    queued_result = gateway._handle_command(queued_command, queued_completion)
    assert 'lease expired' in queued_result['error']
    queued_completion.set_result(queued_result)
    assert gateway._manual_clearance.snapshot(time.monotonic())['selected_m'] == pytest.approx(0.60)

    gateway._completed_future = DashboardGateway._completed_future
    gateway._dispatch_dashboard = DashboardGateway._dispatch_dashboard.__get__(gateway)
    web_result = gateway._dispatch_dashboard(command, owner_id, lease_id)
    assert 'RViz control panel' in web_result.result()['error']


def test_own_auto_return_telemetry_does_not_cancel_pending_request(gateway):
    gateway._explore_return_home_on_complete = True
    gateway._exploration_return_home_status = 'requesting'
    gateway._exploration_return_home_message = 'requesting Return Home'
    gateway._exploration_return_home_session_id = 7
    gateway._exploration_return_home_canceled = False
    gateway._return_start = Future()

    gateway._on_return_home(SimpleNamespace(data=json.dumps({
        'version': 1, 'home': {'x': 1, 'y': 2, 'yaw': 0},
        'returning': True, 'reason': 'l1',
    })))

    assert gateway._exploration_return_home_status == 'requesting'
    assert not gateway._exploration_return_home_canceled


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


def test_lidar_survives_disconnect_grace_and_return_only_while_armed(gateway, monkeypatch):
    from vehicle_dashboard_gateway import gateway as gateway_module

    now = 100.0
    monkeypatch.setattr(gateway_module.time, 'monotonic', lambda: now)
    gateway._web.has_clients = True
    gateway._publish_operator_presence()
    gateway._web.has_clients = False
    assert not gateway._should_poll_lidar()
    now = 105.5
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, armed=True))))
    assert gateway._should_poll_lidar()
    now = 107.0
    gateway._on_drive_state(SimpleNamespace(data=json.dumps(dict(STATE, armed=True))))
    assert not gateway._should_poll_lidar()
    gateway._on_return_home(SimpleNamespace(data=json.dumps({
        'version': 1, 'home': {'x': 1, 'y': 2, 'yaw': 0}, 'returning': True, 'reason': 'l1',
    })))
    assert gateway._should_poll_lidar()
    now = 108.6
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


@pytest.mark.parametrize('kind, endpoint', [
    ('return_home', 'start'), ('cancel_return_home', 'cancel'), ('set_home', 'set_home'),
])
def test_home_commands_call_supervisor_trigger(gateway, kind, endpoint):
    from std_srvs.srv import Trigger

    requests = []
    pending = Future()

    def rpc(request):
        requests.append(request)
        return pending

    gateway._home_services[kind] = SimpleNamespace(
        srv_name=f'/robot/return_home/{endpoint}', service_is_ready=lambda: True, call_async=rpc,
    )
    response = Future()
    assert gateway._handle_command({'type': kind, 'requestId': 'home'}, response) is None
    assert isinstance(requests[0], Trigger.Request)
    pending.set_result(Trigger.Response(success=True))
    assert response.result() == {}


def test_stop_holds_zero_until_a_late_return_request_is_canceled(gateway):
    from std_srvs.srv import Trigger

    returning = Future()
    stops = []

    def stop(_):
        stopped = Future()
        stops.append(stopped)
        return stopped

    gateway._home_services['return_home'] = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda _: returning,
    )
    gateway._navigation_stop = SimpleNamespace(service_is_ready=lambda: True, call_async=stop)
    home = Future()
    assert gateway._handle_command({'type': 'return_home', 'requestId': 'home'}, home) is None
    assert gateway._handle_command({'type': 'soft_stop', 'requestId': 'stop'}, Future()) == {}
    assert gateway.messages[-1] == (0.0, 0.0, 0.0)
    assert len(stops) == 1
    stops[0].set_result(Trigger.Response(success=True))
    assert gateway._stop_needed
    returning.set_result(Trigger.Response(success=True))
    assert home.result() == {'error': 'command superseded by Stop'}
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
