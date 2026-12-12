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

from vehicle_dashboard_gateway.exploration import ExplorationRun
from vehicle_dashboard_gateway.frontier import GridSnapshot, Viewpoint, is_path_clear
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
        'ComputePathToPose': SimpleNamespace(
            Goal=lambda: SimpleNamespace(
                goal=FakePoseStamped(), use_start=True, planner_id='',
            ),
            Result=SimpleNamespace(NONE=0),
        ),
        'GoalStatus': SimpleNamespace(
            STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6,
        ),
        'GetState': SimpleNamespace(Request=lambda: SimpleNamespace()),
        'ExplorationRun': ExplorationRun,
        'GridSnapshot': GridSnapshot,
        'Viewpoint': Viewpoint,
        'select_viewpoint': lambda *_, **__: SimpleNamespace(
            viewpoint=Viewpoint(1.5, 1.5, 0.0), outcome='candidate',
            remaining_frontiers=2,
        ),
        'is_valid_viewpoint': lambda *_: True,
        'is_path_clear': is_path_clear,
        'occupancy_grid_payload': __import__(
            'vehicle_dashboard_gateway.frames', fromlist=['occupancy_grid_payload'],
        ).occupancy_grid_payload,
        'EXPLORATION_MAP_MAX_AGE': 3.0,
        'EXPLORATION_SCAN_MAX_AGE': 1.5,
        'EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS': 100_000_000,
        'MISSION_CLEARANCE_DWELL_S': 1.0,
        'CollisionMonitorState': SimpleNamespace(
            DO_NOTHING=0, STOP=1, SLOWDOWN=2, APPROACH=3, LIMIT=4,
        ),
        'EXPLORATION_NAV2_LIFECYCLE_NODES': (
            'controller_server', 'smoother_server', 'planner_server', 'route_server',
            'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
            'waypoint_follower', 'docking_server',
        ),
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    cls = scope['DashboardGateway']
    node = cls.__new__(cls)
    logger = SimpleNamespace(warning=Mock(), error=Mock(), info=Mock())
    node.__dict__.update(
        _mode='simulation', drive_mode='auto', _lock=RLock(), _commands=deque(),
        _explore_enabled=True, _explore_behavior_tree='/trusted/exploration_nav.xml',
        _return_home_behavior_tree='/trusted/return_home_nav.xml',
        _explore_clearance_m=0.3, _explore_start_footprint=(0.293, 0.181),
        _exploration=ExplorationRun(),
        _exploration_home_pose=None,
        _exploration_home_pending=False,
        _exploration_home_completion=None,
        _exploration_return_home_status='not_requested',
        _exploration_return_home_message=None,
        _exploration_return_home_session_id=0,
        _exploration_return_home_canceled=False,
        _exploration_return_home_preparing=False,
        _exploration_return_home_plan_handle=None,
        _exploration_return_home_plan_future=None,
        _exploration_return_home_result_future=None,
        _exploration_return_home_started_at=-math.inf,
        _exploration_return_home_map_revision=-1,
        _exploration_return_home_target=None,
        _mission=MissionManager(clearance_dwell_s=1.0),
        _mission_exploration_session_id=None,
        _mission_wait_started_at=-math.inf,
        _mission_last_scan_receipt=0,
        _mission_cancel_future=None,
        _mission_cancel_retry_at=-math.inf,
        _mission_cancel_pending=False,
        _collision_monitor_action_type=None,
        _collision_monitor_polygon_name=None,
        _collision_monitor_updated_at=-math.inf,
        _exploration_session_counter=0, _exploration_goal_futures={},
        _scan_receipt=0,
        _exploration_cancel_requested=False, _exploration_cancel_future=None,
        _exploration_cancel_retry_at=-math.inf, _map_receipt=1,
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
        _motion_pending=set(), _mode_canceled_goals=set(), _return_start=None,
        _stop_needed=False, _navigate=action,
        _teleop=TeleopSafety(gate=RosFreshnessGate()),
        _operator_sessions=SimpleNamespace(state=Mock(return_value={'owner_present': True})),
        _controller_active=True,
        _nav2_lifecycle_clients={name: object() for name in scope[
            'EXPLORATION_NAV2_LIFECYCLE_NODES'
        ]},
        _nav2_lifecycle_states={name: True for name in scope[
            'EXPLORATION_NAV2_LIFECYCLE_NODES'
        ]},
        _nav2_lifecycle_updated_at={name: now[0] for name in scope[
            'EXPLORATION_NAV2_LIFECYCLE_NODES'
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
        '_on_exploration_home_set', '_start_exploration_session',
        '_on_goal_response', '_on_nav_result', '_motion_response', '_on_map',
        '_change_drive_mode', '_extra_messages', '_supervise_exploration',
        '_exploration_grid', '_exploration_readiness_error',
        '_nav2_lifecycle_ready',
        '_invalidate_exploration', '_request_exploration_goal_cancel',
        '_on_exploration_cancel_response',
        '_health_tick',
        '_complete_exploration', '_on_exploration_map_saved',
        '_on_exploration_map_saved_result',
        '_begin_auto_return_home', '_auto_return_home_preflight',
        '_supervise_auto_return_home',
        '_on_auto_return_home_plan_response', '_on_auto_return_home_plan_result',
        '_on_auto_return_home_requested', '_set_auto_return_home_status',
        '_cancel_auto_return_home', '_cancel_managed_return_home',
        '_cancel_pending_exploration_start',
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


def start_exploration(gateway):
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
    assert gateway.sent == []
    assert gateway._exploration.waiting_for_map
    gateway._map_receipt += 1
    assert gateway._exploration.observe_map(
        map_receipt=gateway._map_receipt, now=100.1,
    )
    gateway._control_tick()


def test_exploration_start_is_rejected_when_feature_is_disabled(gateway):
    gateway._explore_enabled = False

    result = command(gateway, 'start_exploration')

    assert 'disabled' in result['error']
    assert gateway._exploration.state == 'idle'
    assert gateway.sent == []


def test_exploration_start_requires_fresh_inputs_and_connected_operator(gateway):
    gateway._last_seen.pop('scan')

    result = command(gateway, 'start_exploration')

    assert 'scan' in result['error'].lower() or 'lidar' in result['error'].lower()
    assert gateway._exploration.state == 'idle'
    assert gateway.sent == []


def test_exploration_start_requires_every_nav2_lifecycle_server_active(gateway):
    gateway._nav2_lifecycle_states['collision_monitor'] = False

    result = command(gateway, 'start_exploration')

    assert 'lifecycle' in result['error'].lower()
    assert gateway._exploration.state == 'idle'
    assert gateway.sent == []


def test_exploration_records_home_at_the_validated_start_pose(gateway):
    start_pose = dict(gateway._pose)

    assert command(gateway, 'start_exploration') == {}

    assert gateway._exploration_home_pose == start_pose
    assert gateway._exploration.waiting_for_map
    assert gateway.sent == []


def test_cancel_while_recording_home_prevents_auto_mapping_start(gateway):
    gateway._mode = 'robot'
    gateway._home_services = {
        'set_home': SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda _: gateway.home_future,
        ),
    }
    gateway.home_future = Future()
    completion = Future()
    gateway._exploration_home_pending = True
    gateway._exploration_home_completion = completion

    assert command(gateway, 'cancel_exploration') == {}
    gateway.home_future.set_result(SimpleNamespace(success=True, message='Home set'))
    gateway._on_exploration_home_set(
        gateway.home_future, completion, dict(gateway._pose),
    )

    assert gateway._exploration.state == 'idle'
    assert completion.result()['error'] == (
        'Auto Mapping start was canceled: operator canceled exploration'
    )


def test_robot_exploration_waits_for_supervisor_to_record_validated_home(gateway):
    gateway._mode = 'robot'
    gateway._exploration_readiness_error = lambda *_, **__: None
    start_pose = dict(gateway._pose)
    home_response = Future()
    gateway._home_services = {
        'set_home': SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda _: home_response,
        ),
    }
    completion = Future()

    assert gateway._handle_command(
        {'type': 'start_exploration', 'requestId': 'start'}, completion,
    ) is None
    assert gateway._exploration.state == 'idle'
    assert gateway._exploration_home_pending

    home_response.set_result(SimpleNamespace(success=True, message='Home set'))

    assert completion.result() == {}
    assert not gateway._exploration_home_pending
    assert gateway._exploration_home_pose == start_pose
    assert gateway._exploration.waiting_for_map


def test_exploration_owns_single_internal_nav_goal_and_blocks_click_goals(gateway):
    start_exploration(gateway)

    assert len(gateway.sent) == 1
    assert gateway.sent[0].behavior_tree == '/trusted/exploration_nav.xml'
    assert gateway._exploration_remaining_frontiers == 2
    assert command(gateway, 'start_exploration')['error']
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0)['error']
    assert len(gateway.sent) == 1


def test_selector_receives_current_robot_yaw_and_profile_footprint(gateway):
    observed = {}

    def select(*args, **kwargs):
        observed['args'] = args
        observed['kwargs'] = kwargs
        return SimpleNamespace(
            viewpoint=Viewpoint(1.5, 1.5, 0.0),
            outcome='candidate',
            remaining_frontiers=1,
        )

    gateway._gateway_globals['select_viewpoint'] = select
    start_exploration(gateway)

    assert observed['kwargs'] == {
        'robot_yaw': 0.0,
        'start_footprint': (0.293, 0.181),
    }
    assert gateway._exploration_remaining_frontiers == 1


def test_cancel_before_acceptance_cancels_late_goal_and_never_restarts(gateway):
    start_exploration(gateway)
    future = gateway.action_futures[0]
    gateway._motion_pending.add(future)

    assert command(gateway, 'cancel_exploration') == {}
    assert gateway._exploration.state == 'stopping'

    canceled, result = [], Future()
    handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: result,
        cancel_goal_async=lambda: canceled.append(True) or Future(),
    )
    future.set_result(handle)
    assert canceled == [True]

    result.set_result(SimpleNamespace(status=5))
    gateway._on_nav_result(result)
    gateway._control_tick()
    assert gateway._exploration.state == 'stopped'
    assert len(gateway.sent) == 1


def test_rejected_goal_cancel_retries_without_releasing_navigation_ownership(gateway):
    start_exploration(gateway)
    result, cancel_responses = Future(), []
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: cancel_responses.append(Future()) or cancel_responses[-1],
    )
    gateway.action_futures[0].set_result(handle)
    assert command(gateway, 'cancel_exploration') == {}
    assert len(cancel_responses) == 1

    cancel_responses[0].set_result(SimpleNamespace(goals_canceling=[]))
    gateway.now[0] += 0.3
    gateway._control_tick()
    assert len(cancel_responses) == 2
    assert gateway._exploration.state == 'stopping'
    assert command(gateway, 'navigate_goal', x=3.0, y=3.0, yaw=0.0)['error']

    cancel_responses[1].set_result(SimpleNamespace(goals_canceling=[handle]))
    gateway._control_tick()
    assert len(cancel_responses) == 2
    assert len(gateway.sent) == 1

    result.set_result(SimpleNamespace(status=5))
    assert gateway._exploration.state == 'stopped'


def test_pause_settles_goal_and_resume_reuses_the_session(gateway):
    start_exploration(gateway)
    result, cancellation = Future(), Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: cancellation,
    )
    gateway.action_futures[0].set_result(handle)

    assert command(gateway, 'pause_exploration') == {}
    assert gateway._exploration.state == 'stopping'
    cancellation.set_result(SimpleNamespace(goals_canceling=[handle]))
    result.set_result(SimpleNamespace(status=5))
    assert gateway._exploration.state == 'paused'

    assert command(gateway, 'resume_exploration') == {}
    gateway._control_tick()
    assert not gateway._exploration.waiting_for_map
    assert gateway._exploration.current_goal_id == 'explore-1-1'
    assert gateway._exploration.session_id == 1
    assert gateway._exploration.state == 'running'
    assert len(gateway.sent) == 2
    assert gateway.sent[1].pose.pose.position.x == gateway.sent[0].pose.pose.position.x
    assert gateway.sent[1].pose.pose.position.y == gateway.sent[0].pose.pose.position.y


def test_collision_monitor_waits_then_resumes_the_same_frontier(gateway):
    start_exploration(gateway)
    result, cancel_response = Future(), Future()
    canceled = []
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: canceled.append(cancel_response) or cancel_response,
    )
    gateway.action_futures[0].set_result(handle)
    gateway._mission_readiness_error = lambda *_: None

    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=1, polygon_name='PolygonStop'),
    )
    assert gateway._mission.state == 'waiting_for_obstacle'
    assert gateway._mission.needs_cancel
    assert len(canceled) == 1
    cancel_response.set_result(SimpleNamespace(goals_canceling=[handle]))
    result.set_result(SimpleNamespace(status=5))
    assert gateway._mission.state == 'waiting_for_obstacle'
    assert gateway._exploration.current_goal_id == 'explore-1-1'

    gateway.now[0] = 100.1
    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=0, polygon_name=''),
    )
    gateway._scan_receipt += 1
    gateway._mission_tick()
    assert gateway._mission.state == 'waiting_for_obstacle'
    gateway.now[0] = 101.2
    gateway._scan_receipt += 1
    gateway._mission_tick()

    assert gateway._mission.state == 'resuming'
    assert len(gateway.sent) == 2
    assert gateway.sent[1].pose.pose.position.x == gateway.sent[0].pose.pose.position.x
    assert gateway.sent[1].pose.pose.position.y == gateway.sent[0].pose.pose.position.y
    assert gateway._exploration.current_goal_id == 'explore-1-1'


def test_rejected_obstacle_resume_blocks_without_selecting_another_frontier(gateway):
    start_exploration(gateway)
    result, cancel_response = Future(), Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: cancel_response,
    )
    gateway.action_futures[0].set_result(handle)
    gateway._mission_readiness_error = lambda *_: None
    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=1, polygon_name='PolygonStop'),
    )
    cancel_response.set_result(SimpleNamespace(goals_canceling=[handle]))
    result.set_result(SimpleNamespace(status=5))
    gateway.now[0] = 100.1
    gateway._on_collision_monitor_state(
        SimpleNamespace(action_type=0, polygon_name=''),
    )
    gateway._scan_receipt += 1
    gateway._mission_tick()
    gateway.now[0] = 101.2
    gateway._scan_receipt += 1
    gateway._mission_tick()
    assert len(gateway.action_futures) == 2

    gateway.action_futures[1].set_result(SimpleNamespace(accepted=False))

    assert gateway._mission.state == 'blocked'
    assert gateway._exploration.state == 'blocked'
    assert gateway._exploration.current_goal_id is None
    gateway._control_tick()
    assert len(gateway.sent) == 2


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


def test_same_tick_stop_supersedes_queued_exploration_start(gateway):
    start, stop = Future(), Future()
    gateway._commands.extend([
        ({'type': 'start_exploration', 'requestId': 'start'}, start),
        ({'type': 'soft_stop', 'requestId': 'stop'}, stop),
    ])

    gateway._control_tick()

    assert start.result() == {'error': 'command superseded by Stop'}
    assert stop.result() == {}
    assert gateway._exploration.state == 'idle'
    assert gateway.sent == []


def test_operator_handoff_supersedes_queued_exploration_start(gateway):
    start, release = Future(), Future()
    gateway._commands.extend([
        ({'type': 'start_exploration', 'requestId': 'start'}, start),
        ({'type': '_operator_release', 'requestId': 'handoff'}, release),
    ])

    gateway._control_tick()

    assert start.result() == {'error': 'command superseded by Stop'}
    assert not release.done()
    assert gateway._exploration.state == 'idle'
    assert gateway.sent == []


def test_failed_goal_retries_an_alternate_viewpoint(gateway):
    gateway._gateway_globals['select_viewpoint'] = (
        lambda _, __, ___, attempted, **kwargs: SimpleNamespace(
            viewpoint=Viewpoint(1.5 + len(attempted), 1.5, 0.0),
            outcome='candidate',
        )
    )
    start_exploration(gateway)
    pending = gateway.action_futures[0]
    result = Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: Future(),
    )
    pending.set_result(handle)
    result.set_result(SimpleNamespace(status=6))

    gateway._control_tick()

    assert len(gateway.sent) == 1
    assert gateway._exploration.waiting_for_map
    gateway._map_receipt += 1
    assert gateway._exploration.observe_map(
        map_receipt=gateway._map_receipt, now=100.1,
    )
    gateway._control_tick()

    assert len(gateway.sent) == 2
    assert gateway.sent[0].pose.pose.position.x == pytest.approx(1.5)
    assert gateway.sent[1].pose.pose.position.x == pytest.approx(2.5)


def test_nav2_rejection_waits_for_a_fresh_map_before_retry(gateway):
    start_exploration(gateway)
    rejected = gateway.action_futures[0]

    rejected.set_result(SimpleNamespace(accepted=False))
    gateway._control_tick()

    assert len(gateway.sent) == 1
    assert gateway._exploration.waiting_for_map
    assert not gateway._exploration.selection_due

    gateway._map_receipt += 1
    assert gateway._exploration.observe_map(
        map_receipt=gateway._map_receipt, now=100.1,
    )
    gateway._control_tick()

    assert len(gateway.sent) == 2


def test_successful_goal_waits_for_new_map_reception_even_when_content_is_same(gateway):
    start_exploration(gateway)
    result = Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: Future(),
    )
    gateway.action_futures[0].set_result(handle)
    result.set_result(SimpleNamespace(status=4))
    gateway._control_tick()
    assert len(gateway.sent) == 1
    assert gateway._exploration.waiting_for_map

    gateway._map_receipt += 1
    gateway._exploration.observe_map(map_receipt=gateway._map_receipt, now=100.1)
    gateway._control_tick()

    assert len(gateway.sent) == 2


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


def test_stale_and_future_dated_maps_do_not_refresh_exploration_map(gateway):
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


def test_exploration_state_is_broadcast_only_when_enabled(gateway):
    messages = gateway._extra_messages()

    assert messages == [{
        'version': 1, 'type': 'exploration_state',
        'payload': {
            'state': 'idle', 'reason': None, 'attempts': 0, 'canStart': True,
            'waitingForMap': False,
            'readinessReason': None,
            'canPause': False, 'canResume': False, 'currentGoal': None,
            'discoveredAreaM2': 1.0, 'elapsedSeconds': 0.0,
            'remainingReachableFrontiers': None,
            'mapSaveStatus': 'not_requested', 'mapSaveMessage': None,
            'returnHomeStatus': 'not_requested', 'returnHomeMessage': None,
        },
    }]
    gateway._explore_enabled = False
    assert gateway._extra_messages() == []


def test_exploration_start_waits_for_a_new_map_before_dispatching_a_goal(gateway):
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()

    assert gateway.sent == []
    payload = gateway._extra_messages()[0]['payload']
    assert payload['waitingForMap'] is True
    assert payload['state'] == 'running'

    gateway._map_receipt += 1
    gateway._exploration.observe_map(map_receipt=gateway._map_receipt, now=100.1)
    gateway._control_tick()

    assert len(gateway.sent) == 1
    assert gateway._extra_messages()[0]['payload']['waitingForMap'] is False


def test_blocked_safe_frontier_requests_manual_mapping_without_dispatching_a_goal(gateway):
    gateway._gateway_globals['select_viewpoint'] = lambda *_, **__: SimpleNamespace(
        viewpoint=None, outcome='blocked', remaining_frontiers=0,
    )

    start_exploration(gateway)

    payload = gateway._extra_messages()[0]['payload']
    assert payload['state'] == 'blocked'
    assert payload['reason'] == 'Manual mapping required before Auto Mapping'
    assert payload['canStart'] is True
    assert gateway.sent == []


def test_exploration_state_reports_why_start_is_not_ready(gateway):
    gateway._exploration_readiness_error = lambda *_, **__: 'LiDAR scan is stale'

    payload = gateway._extra_messages()[0]['payload']

    assert payload['canStart'] is False
    assert payload['readinessReason'] == 'LiDAR scan is stale'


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


def test_exploration_readiness_identifies_inactive_nav2_lifecycle_server(gateway):
    gateway._nav2_lifecycle_states['docking_server'] = False

    reason = gateway._exploration_readiness_error(100.0)

    assert reason == 'Nav2 lifecycle servers are not active: docking_server'


def test_exploration_readiness_includes_lidar_rejection_diagnostic(gateway):
    """Include the most recent scan rejection in mapping readiness state."""
    gateway._last_seen.pop('scan')
    frame_id = 'mecanum_vehicle/lidar'
    gateway._last_scan_rejection = f'unexpected frame_id {frame_id!r}'

    reason = gateway._exploration_readiness_error(100.0)

    assert reason == f'LiDAR scan is stale (unexpected frame_id {frame_id!r})'


def test_gateway_does_not_poll_nav2_lifecycle_services_before_navigation_is_ready(gateway):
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


def test_completed_exploration_saves_map_when_configured(gateway):
    saves = []
    gateway._explore_auto_save_on_complete = True
    gateway._save_map = lambda completion: saves.append(completion)
    assert gateway._exploration.start(session_id=1, now=100.0, map_receipt=1)

    gateway._complete_exploration()

    assert gateway._exploration.state == 'completed'
    assert gateway._exploration_map_save_status == 'saving'
    assert len(saves) == 1
    saves[0].set_result({})
    assert gateway._exploration_map_save_status == 'saved'
    payload = gateway._extra_messages()[0]['payload']
    assert payload['mapSaveStatus'] == 'saved'


def test_failed_automatic_map_save_is_reported(gateway):
    gateway._explore_auto_save_on_complete = True
    gateway._save_map = lambda _: {'error': 'map service unavailable'}
    assert gateway._exploration.start(session_id=1, now=100.0, map_receipt=1)

    gateway._complete_exploration()

    payload = gateway._extra_messages()[0]['payload']
    assert payload['mapSaveStatus'] == 'failed'
    assert payload['mapSaveMessage'] == 'map service unavailable'


def test_operator_stop_does_not_auto_save_map(gateway):
    saves = []
    gateway._explore_auto_save_on_complete = True
    gateway._save_map = lambda completion: saves.append(completion)
    assert command(gateway, 'start_exploration') == {}

    assert command(gateway, 'cancel_exploration') == {}

    assert gateway._exploration.state == 'stopped'
    assert saves == []


def _prepare_auto_home(gateway):
    gateway._mode = 'robot'
    gateway._explore_return_home_on_complete = True
    gateway._exploration.start(session_id=4, now=100.0, map_receipt=1)
    gateway._exploration.complete()
    gateway._exploration_return_home_session_id = 4
    gateway._exploration_return_home_canceled = False
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.0}
    drive = {
        'linked': True, 'armed': True, 'auto_locked': True,
        'stop_reason': 'none', 'returning_home': False, 'home': home,
    }
    gateway._drive_state = SimpleNamespace(message=lambda _: {'payload': drive})
    gateway._home_services = {
        'prepare_managed_return_home': SimpleNamespace(service_is_ready=lambda: True),
        'cancel_return_home': SimpleNamespace(service_is_ready=lambda: True),
    }
    gateway._exploration_readiness_error = lambda *_, **__: None
    gateway._mission_readiness_error = lambda *_, **__: None
    gateway.plan_future = Future()
    gateway.plan_goals = []
    gateway._compute_path_to_pose = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal: gateway.plan_goals.append(goal) or gateway.plan_future,
    )
    gateway.return_requests = []
    gateway._request_service = lambda client, request, completion, starts_return=False: (
        gateway.return_requests.append(completion)
    )


def _path_pose(x, y):
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))


def test_auto_return_home_requires_safe_planned_known_path(gateway):
    _prepare_auto_home(gateway)

    gateway._begin_auto_return_home(4)
    handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: gateway.plan_result,
    )
    gateway.plan_result = Future()
    gateway.plan_future.set_result(handle)
    gateway.plan_result.set_result(SimpleNamespace(result=SimpleNamespace(
        error_code=0, error_msg='',
        path=SimpleNamespace(poses=[_path_pose(0.45, 0.55), _path_pose(0.55, 0.55)]),
    )))

    assert gateway._exploration_return_home_status == 'requesting', (
        gateway._exploration_return_home_status,
        gateway._exploration_return_home_message,
    )
    assert len(gateway.return_requests) == 1
    assert gateway._exploration_return_home_status == 'requesting'
    home = gateway._exploration_return_home_target
    gateway.return_requests[0].set_result({})
    assert gateway._exploration_return_home_status == 'running', (
        gateway._exploration_return_home_status,
        gateway._exploration_return_home_message,
    )
    assert gateway._mission.source == 'return_home'
    assert gateway._mission.goal == home
    assert gateway.plan_goals[0].planner_id == 'ExploreGridBased'
    assert gateway.sent[-1].behavior_tree == '/trusted/return_home_nav.xml'
    assert gateway.sent[-1].pose.pose.position.x == home['x']
    assert gateway.sent[-1].pose.pose.position.y == home['y']


def test_simulation_auto_return_home_uses_the_mission_goal_lane(gateway):
    gateway._exploration.start(session_id=5, now=100.0, map_receipt=1)
    gateway._exploration.complete()
    gateway._exploration_return_home_session_id = 5
    gateway._explore_return_home_on_complete = True
    gateway._exploration_home_pose = {'x': 0.55, 'y': 0.55, 'yaw': 0.4}
    gateway._exploration_readiness_error = lambda *_, **__: None
    gateway._mission_readiness_error = lambda *_, **__: None
    gateway.plan_future = Future()
    gateway.plan_goals = []
    gateway._compute_path_to_pose = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda goal: gateway.plan_goals.append(goal) or gateway.plan_future,
    )
    gateway._begin_auto_return_home(5)
    gateway.plan_result = Future()
    gateway.plan_future.set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: gateway.plan_result,
    ))
    gateway.plan_result.set_result(SimpleNamespace(result=SimpleNamespace(
        error_code=0, error_msg='',
        path=SimpleNamespace(poses=[_path_pose(0.45, 0.55), _path_pose(0.55, 0.55)]),
    )))

    assert gateway._mission.source == 'return_home'
    assert gateway._mission.goal == gateway._exploration_home_pose
    assert gateway.plan_goals[0].planner_id == 'ExploreGridBased'
    assert gateway.sent[-1].pose.pose.position.x == 0.55
    assert gateway.sent[-1].pose.pose.position.y == 0.55
    assert gateway.sent[-1].behavior_tree == '/trusted/return_home_nav.xml'
    assert gateway._exploration_return_home_status == 'running'


def test_return_home_wait_resumes_the_same_mission_and_home_goal(gateway):
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.4}
    mission = gateway._mission
    assert mission.start('home-5', home, source='return_home')
    assert mission.goal_accepted()
    assert mission.obstacle_detected(now=100.0)
    assert mission.cancellation_settled()
    assert not mission.observe_clearance(
        valid=True, clear=True, now=100.1, observation_id=1,
    )
    assert mission.observe_clearance(
        valid=True, clear=True, now=101.2, observation_id=2,
    )
    assert mission.begin_resume(readiness_ok=True)

    assert gateway._resume_held_mission_goal() is None

    assert gateway._mission.mission_id == 'home-5'
    assert gateway._mission.goal == home
    assert gateway._mission.source == 'return_home'
    assert gateway.sent[-1].pose.pose.position.x == home['x']
    assert gateway.sent[-1].pose.pose.position.y == home['y']
    assert gateway.sent[-1].behavior_tree == '/trusted/return_home_nav.xml'


@pytest.mark.parametrize('response_error', [False, True])
def test_canceled_pending_return_home_goal_does_not_cancel_next_mission(
    gateway, response_error,
):
    gateway._explore_return_home_on_complete = True
    gateway._exploration_return_home_session_id = 5
    gateway._exploration_return_home_status = 'running'
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.0}
    completion = Future()

    assert gateway._send_navigation_goal(
        {'type': 'navigate_goal', 'requestId': 'auto-home-5', **home},
        completion,
        behavior_tree=gateway._return_home_behavior_tree,
        mission_source='return_home',
    ) is None
    pending_goal = gateway.action_futures[-1]

    gateway._cancel_auto_return_home('operator stopped navigation')

    assert gateway._mission_cancel_pending
    assert gateway._exploration_return_home_status == 'skipped'
    if response_error:
        pending_goal.set_exception(RuntimeError('goal response failed'))
    else:
        pending_goal.set_result(SimpleNamespace(accepted=False))

    assert not gateway._mission_cancel_pending
    assert gateway._exploration_return_home_status == 'skipped'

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


def test_late_return_home_stop_retries_cancel_send_failure(gateway):
    gateway._explore_return_home_on_complete = True
    gateway._exploration_return_home_session_id = 5
    gateway._exploration_return_home_status = 'running'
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
        {'type': 'navigate_goal', 'requestId': 'auto-home-5', **home},
        Future(),
        behavior_tree=gateway._return_home_behavior_tree,
        mission_source='return_home',
    ) is None
    gateway._cancel_auto_return_home('operator stopped navigation')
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


@pytest.mark.parametrize(('status', 'expected'), [(4, 'completed'), (6, 'failed')])
def test_managed_return_home_terminal_result_is_reported(gateway, status, expected):
    home = {'x': 0.55, 'y': 0.55, 'yaw': 0.0}
    assert gateway._mission.start('auto-home-5', home, source='return_home')
    assert gateway._mission.goal_accepted()
    gateway._exploration_return_home_status = 'running'
    gateway._navigation.begin_goal('auto-home-5')
    gateway._navigation.goal_response(True)
    result = Future()
    result.set_result(SimpleNamespace(status=status))

    gateway._on_nav_result(result)

    assert gateway._exploration_return_home_status == expected
    assert gateway._exploration_return_home_message


def test_auto_return_home_rejects_path_outside_known_map(gateway):
    _prepare_auto_home(gateway)
    gateway._begin_auto_return_home(4)
    gateway.plan_result = Future()
    gateway.plan_future.set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: gateway.plan_result,
    ))
    gateway.plan_result.set_result(SimpleNamespace(result=SimpleNamespace(
        error_code=0, error_msg='',
        path=SimpleNamespace(poses=[_path_pose(0.45, 0.55), _path_pose(2.0, 0.55)]),
    )))

    assert gateway.return_requests == []
    assert gateway._exploration_return_home_status == 'skipped'
    assert 'known free space' in gateway._exploration_return_home_message


def test_stop_during_auto_return_path_check_prevents_return_request(gateway):
    _prepare_auto_home(gateway)
    gateway._begin_auto_return_home(4)
    gateway._cancel_auto_return_home('operator stopped navigation')
    gateway.plan_future.set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: Future(),
    ))

    assert gateway._exploration_return_home_status == 'skipped'
    assert gateway._exploration_return_home_message == 'operator stopped navigation'
    assert gateway.return_requests == []


def test_cancel_during_managed_return_home_preparation_clears_supervisor(gateway):
    _prepare_auto_home(gateway)
    canceled = []
    gateway._home_services['cancel_return_home'] = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: canceled.append(True) or Future(),
    )
    gateway._begin_auto_return_home(4)
    gateway.plan_result = Future()
    gateway.plan_future.set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: gateway.plan_result,
    ))
    gateway.plan_result.set_result(SimpleNamespace(result=SimpleNamespace(
        error_code=0, error_msg='',
        path=SimpleNamespace(poses=[_path_pose(0.45, 0.55), _path_pose(0.55, 0.55)]),
    )))

    assert gateway._exploration_return_home_status == 'requesting'
    gateway._cancel_auto_return_home('operator stopped navigation')
    gateway.return_requests[0].set_result({})

    assert gateway._exploration_return_home_status == 'skipped'
    assert canceled == [True]


def test_auto_return_home_path_check_cancels_when_readiness_is_lost(gateway):
    _prepare_auto_home(gateway)
    gateway._begin_auto_return_home(4)
    gateway._exploration_readiness_error = lambda *_, **__: 'LiDAR is stale'

    gateway._supervise_auto_return_home(100.1)

    assert gateway._exploration_return_home_canceled
    assert gateway._exploration_return_home_status == 'skipped'
    assert gateway._exploration_return_home_message == 'LiDAR is stale'


@pytest.mark.parametrize('accepted', [True, False])
def test_cancel_during_goal_submission_preserves_cancel_status(gateway, accepted):
    _prepare_auto_home(gateway)
    gateway._begin_auto_return_home(4)
    gateway._cancel_auto_return_home('operator stopped navigation')
    canceled = []
    handle = SimpleNamespace(
        accepted=accepted,
        cancel_goal_async=lambda: canceled.append(True) or Future(),
    )

    gateway.plan_future.set_result(handle)

    assert canceled == ([True] if accepted else [])
    assert gateway._exploration_return_home_status == 'skipped'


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
