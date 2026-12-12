"""Gateway exploration ownership tests without a running ROS graph."""

import ast
from collections import deque
from concurrent.futures import Future
import math
from pathlib import Path
from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vehicle_dashboard_gateway.mission_manager import MissionManager
from vehicle_dashboard_gateway.nav_diagnostics import NavDiagnosticSink
from vehicle_dashboard_gateway.navigation import NavigationLifecycle
from vehicle_dashboard_gateway.safety import RosFreshnessGate, TeleopSafety


SOURCE = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'


class FakeGoal:
    def __init__(self):
        self.pose = SimpleNamespace(
            header=SimpleNamespace(frame_id='', stamp=None),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(z=0.0, w=1.0),
            ),
        )
        self.behavior_tree = ''


class FakePoseStamped:
    def __init__(self):
        self.header = SimpleNamespace(frame_id='', stamp=None)
        self.pose = SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0),
            orientation=SimpleNamespace(z=0.0, w=1.0),
        )


@pytest.fixture
def gateway():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    tree.body = [ast.parse('from __future__ import annotations').body[0]] + [
        item for item in tree.body if isinstance(item, ast.ClassDef)
        and item.name == 'DashboardGateway'
    ]
    now = [100.0]
    sent = []
    action_futures = []
    action = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal, **_: sent.append(goal) or action_futures.append(Future())
        or action_futures[-1],
    )
    scope = {
        'Node': object,
        'NavDiagnosticSink': NavDiagnosticSink,
        'Any': object,
        'Future': Future,
        'math': math,
        'time': SimpleNamespace(
            monotonic=lambda: now[0], monotonic_ns=lambda: 123456789,
        ),
        'Bool': SimpleNamespace,
        'PoseStamped': FakePoseStamped,
        'Trigger': SimpleNamespace(Request=lambda: SimpleNamespace()),
        'NavigateToPose': SimpleNamespace(Goal=FakeGoal),
        'GoalStatus': SimpleNamespace(
            STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6,
        ),
        'GetState': SimpleNamespace(Request=lambda: SimpleNamespace()),
        'occupancy_grid_payload': __import__(
            'vehicle_dashboard_gateway.frames', fromlist=['occupancy_grid_payload'],
        ).occupancy_grid_payload,
        'MAP_MAX_AGE_S': 3.0,
        'SCAN_MAX_AGE_S': 1.5,
        'MAP_FUTURE_TOLERANCE_NS': 100_000_000,
        'MISSION_CLEARANCE_DWELL_S': 1.0,
        'CollisionMonitorState': SimpleNamespace(
            DO_NOTHING=0, STOP=1, SLOWDOWN=2, APPROACH=3, LIMIT=4,
        ),
        'SINGLE_GOAL_NODES': (
            'controller_server', 'planner_server', 'velocity_smoother',
            'collision_monitor', 'bt_navigator',
        ),
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    cls = scope['DashboardGateway']
    node = cls.__new__(cls)
    logger = SimpleNamespace(warning=Mock(), error=Mock(), info=Mock())
    node.__dict__.update(
        _mode='simulation', drive_mode='auto', _lock=RLock(), _commands=deque(),
        _mission=MissionManager(clearance_dwell_s=1.0),
        _mission_wait_started_at=-math.inf,
        _mission_last_scan_receipt=0,
        _mission_cancel_future=None,
        _mission_cancel_retry_at=-math.inf,
        _mission_cancel_pending=False,
        _collision_monitor_action_type=None,
        _collision_monitor_polygon_name=None,
        _collision_monitor_updated_at=-math.inf,
        _scan_receipt=0,
        _map_receipt=1,
        _map_ros_stamp_ns=100_000_000_000, _last_seen={
            'map': now[0], 'scan': now[0], 'odom': now[0],
            'map_to_base': now[0], 'controller': now[0],
        },
        _map={
            'width': 10, 'height': 10, 'resolution': 0.1,
            'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'data': tuple([0] * 100),
        }, _map_revision=1, _pose={'x': 1.0, 'y': 1.0, 'yaw': 0.0},
        _navigation=NavigationLifecycle(), _goal_handle=None,
        _current_nav_attempt=None, _nav_diagnostics=[],
        _motion_pending=set(), _mode_canceled_goals=set(),
        _stop_needed=False, _navigate=action,
        _teleop=TeleopSafety(gate=RosFreshnessGate()),
        _operator_sessions=SimpleNamespace(state=Mock(return_value={'owner_present': True})),
        _controller_active=True,
        _nav2_lifecycle_clients={name: object() for name in scope[
            'SINGLE_GOAL_NODES'
        ]},
        _nav2_lifecycle_states={name: True for name in scope[
            'SINGLE_GOAL_NODES'
        ]},
        _nav2_lifecycle_updated_at={name: now[0] for name in scope[
            'SINGLE_GOAL_NODES'
        ]},
        _lidar_link=None, _lidar_state=None,
        _drive_auto_publisher=SimpleNamespace(publish=lambda _: None),
        _velocity_publisher=SimpleNamespace(publish=lambda _: None),
        _twist=lambda value: value,
        now=now, action_futures=action_futures, sent=sent,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=100_000_000_000,
            to_msg=lambda: SimpleNamespace(sec=100, nanosec=0),
        )),
        get_logger=lambda: logger,
        diagnostic_logger=logger,
        _nav_diagnostic_sink=SimpleNamespace(submit=logger.warning),
    )
    for method in (
        '_handle_command', '_control_tick', '_send_navigation_goal',
        '_on_goal_response', '_on_nav_result', '_motion_response', '_on_map',
        '_change_drive_mode',
        '_nav2_lifecycle_ready',
        '_health_tick',
        '_on_collision_monitor_state', '_mission_readiness_error',
        '_mission_safety_fault', '_invalidate_mission',
        '_request_mission_goal_cancel', '_on_mission_cancel_response',
        '_resume_held_mission_goal', '_mission_tick',
        '_operator_present',
        '_record_nav_diagnostic', '_flush_nav_diagnostics',
        '_start_nav_diagnostic_sink',
    ):
        if hasattr(cls, method):
            setattr(node, method, getattr(cls, method).__get__(node))
    node._gateway_globals = scope
    return node


def command(gateway, kind, **fields):
    return gateway._handle_command(
        {'type': kind, 'requestId': f'test-{kind}', **fields}, Future(),
    )


def accept_navigation_goal(gateway):
    result = Future()
    canceled = []
    handle = SimpleNamespace(
        accepted=True,
        goal_id=SimpleNamespace(uuid=list(range(16))),
        cancel_goal_async=lambda: canceled.append(True) or Future(),
        get_result_async=lambda: result,
    )
    gateway.action_futures[-1].set_result(handle)
    return result, canceled


def test_navigation_obstacle_wait_resubmits_the_original_pose(gateway):
    gateway._mission_readiness_error = lambda *_: None
    assert command(gateway, 'navigate_goal', x=2.0, y=3.0, yaw=0.5) is None
    first_result, cancel_response = Future(), Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: first_result,
        cancel_goal_async=lambda: cancel_response,
    )
    gateway.action_futures[0].set_result(handle)
    assert gateway._mission.state == 'navigating'
    first_goal = gateway.sent[0]

    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=1, polygon_name='PolygonStop'),
    )
    cancel_response.set_result(SimpleNamespace(goals_canceling=[handle]))
    first_result.set_result(SimpleNamespace(status=5))
    assert gateway._mission.state == 'waiting_for_obstacle'

    gateway.now[0] = 100.1
    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=0, polygon_name=''),
    )
    gateway._scan_receipt += 1
    gateway._mission_tick()
    gateway.now[0] = 101.2
    gateway._scan_receipt += 1
    gateway._mission_tick()

    assert gateway._mission.state == 'resuming'
    assert len(gateway.sent) == 2
    assert gateway.sent[1].pose.pose.position.x == first_goal.pose.pose.position.x
    assert gateway.sent[1].pose.pose.position.y == first_goal.pose.pose.position.y
    assert gateway.sent[1].pose.pose.orientation.z == first_goal.pose.pose.orientation.z
    assert gateway.sent[1].pose.pose.orientation.w == first_goal.pose.pose.orientation.w

    second_result = Future()
    gateway.action_futures[1].set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: second_result,
    ))
    assert gateway._mission.state == 'navigating'


def test_same_tick_stop_supersedes_queued_auto_mode_request(gateway):
    start, stop = Future(), Future()
    gateway._commands.extend([
        ({'type': 'set_drive_mode', 'mode': 'auto', 'requestId': 'start'}, start),
        ({'type': 'soft_stop', 'requestId': 'stop'}, stop),
    ])

    gateway._control_tick()

    assert start.result() == {'error': 'command superseded by Stop'}
    assert stop.result() == {}
    assert gateway.sent == []


def test_operator_handoff_supersedes_queued_auto_mode_request(gateway):
    start, release = Future(), Future()
    gateway._commands.extend([
        ({'type': 'set_drive_mode', 'mode': 'auto', 'requestId': 'start'}, start),
        ({'type': '_operator_release', 'requestId': 'handoff'}, release),
    ])

    gateway._control_tick()

    assert start.result() == {'error': 'command superseded by Stop'}
    assert not release.done()
    assert gateway.sent == []


def test_duplicate_map_receipt_increments_counter_without_changing_revision(gateway):
    from nav_msgs.msg import OccupancyGrid

    message = OccupancyGrid()
    message.header.stamp.sec = 100
    message.info.width = 10
    message.info.height = 10
    message.info.resolution = 0.1
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 100
    initial_revision = gateway._map_revision
    initial_receipt = gateway._map_receipt

    gateway._on_map(message)
    gateway._on_map(message)

    assert gateway._map_revision == initial_revision
    assert gateway._map_receipt == initial_receipt + 2


def test_stale_and_future_dated_maps_do_not_refresh_live_map(gateway):
    from nav_msgs.msg import OccupancyGrid

    message = OccupancyGrid()
    message.header.stamp.sec = 95
    message.info.width = 10
    message.info.height = 10
    message.info.resolution = 0.1
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 100
    receipt = gateway._map_receipt

    gateway._on_map(message)
    message.header.stamp.sec = 101
    gateway._on_map(message)

    assert gateway._map_receipt == receipt


def test_single_goal_only_waits_for_launched_servers(gateway):
    gateway._nav2_lifecycle_clients = {
        name: object() for name in (
            'planner_server', 'controller_server', 'velocity_smoother',
            'collision_monitor', 'bt_navigator',
        )
    }
    gateway._nav2_lifecycle_states.clear()
    assert set(gateway._nav2_lifecycle_unready(100.0)) == set(gateway._nav2_lifecycle_clients)
    gateway._nav2_lifecycle_states.update(dict.fromkeys(gateway._nav2_lifecycle_clients, True))
    assert gateway._nav2_lifecycle_unready(100.0) == []
    gateway._nav2_lifecycle_states['collision_monitor'] = False
    assert gateway._nav2_lifecycle_unready(100.0) == ['collision_monitor']


def test_gateway_does_not_poll_nav2_lifecycle_services_before_navigation_is_ready(gateway):
    gateway._terminal_obstacle_stop = True
    calls = []

    class ServiceClient:
        def service_is_ready(self):
            return True

        def call_async(self, _request):
            calls.append(True)
            return Future()

    gateway._controllers = SimpleNamespace(service_is_ready=lambda: False)
    gateway._amcl_state = SimpleNamespace(service_is_ready=lambda: False)
    gateway._nav2_lifecycle_clients = {
        name: ServiceClient() for name in gateway._nav2_lifecycle_clients
    }
    gateway._nav2_lifecycle_pending = {}
    gateway._nav2_lifecycle_requested_at = {}
    gateway._navigate.server_is_ready = lambda: False

    gateway._health_tick()

    assert calls == []


def test_gateway_polls_other_lifecycle_servers_only_after_bt_navigator_is_active(gateway):
    gateway._terminal_obstacle_stop = True
    calls = []
    names = tuple(gateway._nav2_lifecycle_clients)

    class ServiceClient:
        def __init__(self, name):
            self.name = name

        def service_is_ready(self):
            return True

        def call_async(self, _request):
            calls.append(self.name)
            return Future()

    gateway._controllers = SimpleNamespace(service_is_ready=lambda: False)
    gateway._amcl_state = SimpleNamespace(service_is_ready=lambda: False)
    gateway._nav2_lifecycle_clients = {
        name: ServiceClient(name) for name in names
    }
    gateway._nav2_lifecycle_pending = {}
    gateway._nav2_lifecycle_requested_at = {}
    gateway._nav2_lifecycle_states = {name: False for name in names}
    gateway._nav2_lifecycle_updated_at = {name: 100.0 for name in names}
    gateway._navigate.server_is_ready = lambda: True

    gateway._health_tick()

    assert calls == ['bt_navigator']

    gateway._nav2_lifecycle_pending.clear()
    gateway._nav2_lifecycle_states['bt_navigator'] = True
    gateway._health_tick()

    assert set(calls[1:]) == set(names) - {'bt_navigator'}


def test_gateway_main_uses_three_executor_threads_for_exact_stamp_tf_waits():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    main = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == 'main'
    )
    calls = [
        node for node in ast.walk(main)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == 'MultiThreadedExecutor'
    ]

    assert len(calls) == 1
    assert any(
        keyword.arg == 'num_threads'
        and isinstance(keyword.value, ast.Constant)
        and keyword.value.value == 3
        for keyword in calls[0].keywords
    )


def test_transform_freshness_timer_uses_steady_clock():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    gateway = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'DashboardGateway'
    )
    init = next(
        node for node in gateway.body
        if isinstance(node, ast.FunctionDef) and node.name == '__init__'
    )
    timer = next(
        node for node in ast.walk(init)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == 'create_timer'
        and len(node.args) > 1
        and isinstance(node.args[1], ast.Attribute)
        and node.args[1].attr == '_transform_tick'
    )

    clock = next(keyword.value for keyword in timer.keywords if keyword.arg == 'clock')
    assert isinstance(clock, ast.Call)
    assert isinstance(clock.func, ast.Name) and clock.func.id == 'SteadyClock'


@pytest.mark.parametrize('response_error', [False, True])
def test_canceled_pending_goal_does_not_cancel_next_mission(
    gateway, response_error,
):
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.0}
    completion = Future()

    assert gateway._send_navigation_goal(
        {'type': 'navigate_goal', 'requestId': 'first-mission', **home},
        completion,
    ) is None
    pending_goal = gateway.action_futures[-1]

    gateway._invalidate_mission('stop', terminal_state='canceled')
    gateway._request_mission_goal_cancel(force=True)

    assert gateway._mission_cancel_pending
    if response_error:
        pending_goal.set_exception(RuntimeError('goal response failed'))
    else:
        pending_goal.set_result(SimpleNamespace(accepted=False))

    assert not gateway._mission_cancel_pending

    canceled_next_goal = []
    next_goal_future = Future()
    next_result_future = Future()
    gateway._navigate.send_goal_async = lambda *_args, **_kwargs: next_goal_future
    next_goal_handle = SimpleNamespace(
        accepted=True,
        cancel_goal_async=lambda: canceled_next_goal.append(True) or Future(),
        get_result_async=lambda: next_result_future,
    )
    assert gateway._send_navigation_goal(
        {'type': 'navigate_goal', 'requestId': 'new-mission', **home}, Future(),
    ) is None
    next_goal_future.set_result(next_goal_handle)

    assert gateway._mission.state == 'navigating'
    assert canceled_next_goal == []


def test_late_goal_stop_retries_cancel_send_failure(gateway):
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.0}
    result = Future()
    cancel_response = Future()
    cancel_attempts = []

    def cancel_goal():
        cancel_attempts.append(True)
        if len(cancel_attempts) == 1:
            raise RuntimeError('cancel service transport failed')
        return cancel_response

    pending_goal = Future()
    gateway._navigate.send_goal_async = lambda *_args, **_kwargs: pending_goal
    assert gateway._send_navigation_goal(
        {'type': 'navigate_goal', 'requestId': 'first-mission', **home},
        Future(),
    ) is None
    gateway._invalidate_mission('stop', terminal_state='canceled')
    gateway._request_mission_goal_cancel(force=True)
    handle = SimpleNamespace(
        accepted=True,
        cancel_goal_async=cancel_goal,
        get_result_async=lambda: result,
    )

    pending_goal.set_result(handle)

    assert cancel_attempts == [True]
    assert gateway._mission_cancel_pending
    gateway._mission_cancel_retry_at = -float('inf')
    gateway._mission_tick()
    assert cancel_attempts == [True, True]
    assert not gateway._mission_cancel_pending

    cancel_response.set_result(SimpleNamespace(goals_canceling=[handle]))
    result.set_result(SimpleNamespace(status=5))
    assert not gateway._mission_cancel_pending

    canceled_next_goal = []
    next_goal_future = Future()
    next_result_future = Future()
    gateway._navigate.send_goal_async = lambda *_args, **_kwargs: next_goal_future
    next_goal_handle = SimpleNamespace(
        accepted=True,
        cancel_goal_async=lambda: canceled_next_goal.append(True) or Future(),
        get_result_async=lambda: next_result_future,
    )
    assert gateway._send_navigation_goal(
        {'type': 'navigate_goal', 'requestId': 'new-mission', **home}, Future(),
    ) is None
    next_goal_future.set_result(next_goal_handle)

    assert gateway._mission.state == 'navigating'
    assert canceled_next_goal == []


def test_rviz_soft_stop_is_correlated_and_flushed_after_control_tick(gateway):
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None

    assert command(
        gateway, 'soft_stop', requestId='rviz-control-rviz-start-stop-7',
    ) == {}
    assert gateway.diagnostic_logger.warning.call_count == 0

    gateway._control_tick()

    assert gateway.diagnostic_logger.warning.call_count == 1
    event = gateway.diagnostic_logger.warning.call_args.args[0]
    assert event.startswith('nav_gateway_goal_stop steady_ns=123456789 ')
    assert "request_id='test-navigate_goal'" in event
    assert 'reason=rviz_stop' in event
    assert 'stop_command=soft_stop' in event
    assert "stop_command_id='rviz-control-rviz-start-stop-7'" in event
    assert 'goal_uuid=' not in event


def test_accepted_goal_stop_and_result_keep_first_reason_and_goal_uuid(gateway):
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None
    result, canceled = accept_navigation_goal(gateway)

    assert command(
        gateway, 'soft_stop', requestId='rviz-control-rviz-stop-8',
    ) == {}
    assert canceled == [True]
    gateway._control_tick()
    stop_event = gateway.diagnostic_logger.warning.call_args.args[0]
    assert stop_event.startswith('nav_gateway_goal_stop ')
    assert 'goal_uuid=000102030405060708090a0b0c0d0e0f' in stop_event
    assert 'reason=rviz_stop' in stop_event

    result.set_result(SimpleNamespace(
        status=5, result=SimpleNamespace(error_code=0),
    ))
    gateway._control_tick()

    assert gateway.diagnostic_logger.warning.call_count == 2
    result_event = gateway.diagnostic_logger.warning.call_args.args[0]
    assert result_event.startswith('nav_gateway_goal_result ')
    assert 'reason=nav2_canceled' in result_event
    assert 'status=5' in result_event and 'error_code=0' in result_event


def test_nav2_success_is_recorded_when_no_prior_stop_was_requested(gateway):
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None
    result, _ = accept_navigation_goal(gateway)
    result.set_result(SimpleNamespace(
        status=4, result=SimpleNamespace(error_code=0),
    ))

    gateway._control_tick()

    assert gateway.diagnostic_logger.warning.call_count == 1
    event = gateway.diagnostic_logger.warning.call_args.args[0]
    assert event.startswith('nav_gateway_goal_stop ')
    assert 'reason=nav2_succeeded' in event
    assert 'status=4' in event and 'error_code=0' in event


def test_gateway_diagnostic_logger_failure_does_not_interrupt_stop(gateway):
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None
    _, canceled = accept_navigation_goal(gateway)
    gateway.diagnostic_logger.warning.side_effect = RuntimeError('logger stopped')
    gateway._start_nav_diagnostic_sink()
    try:
        assert command(
            gateway, 'soft_stop', requestId='rviz-control-rviz-stop-9',
        ) == {}
        gateway._control_tick()
    finally:
        gateway._nav_diagnostic_sink.close()

    assert canceled == [True]
    assert gateway._mission.state == 'canceled'
    gateway.diagnostic_logger.warning.assert_called_once()


@pytest.mark.parametrize(
    'polygon, expected_reason', [
        ('invalid source', 'collision_monitor_invalid_source'),
        ('PolygonStop', 'collision_monitor_stop'),
    ],
)
def test_collision_stop_reason_distinguishes_invalid_source_from_polygon(
    gateway, polygon, expected_reason,
):
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None
    _, canceled = accept_navigation_goal(gateway)
    gateway._terminal_obstacle_stop = True

    gateway._on_collision_monitor_state(SimpleNamespace(action_type=1, polygon_name=polygon))
    gateway._flush_nav_diagnostics()

    assert canceled == [True]
    event = gateway.diagnostic_logger.warning.call_args.args[0]
    assert 'reason=' + expected_reason in event


def test_control_tick_returns_while_nav_diagnostic_sink_is_blocked(gateway):
    from threading import Event, Thread

    entered, release, tick_done = Event(), Event(), Event()

    def slow_warning(_message):
        entered.set()
        release.wait(timeout=5)

    gateway.diagnostic_logger.warning.side_effect = slow_warning
    gateway._start_nav_diagnostic_sink()
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0) is None
    accept_navigation_goal(gateway)
    assert command(gateway, 'soft_stop') == {}

    def tick():
        gateway._control_tick()
        tick_done.set()

    control = Thread(target=tick, daemon=True)
    control.start()
    try:
        assert entered.wait(timeout=2), 'the diagnostic must reach the blocked sink'
        assert tick_done.wait(timeout=0.3), 'diagnostic logging blocked the control tick'
    finally:
        release.set()
        control.join(timeout=2)
        sink = getattr(gateway, '_nav_diagnostic_sink', None)
        if sink is not None:
            sink.close()
