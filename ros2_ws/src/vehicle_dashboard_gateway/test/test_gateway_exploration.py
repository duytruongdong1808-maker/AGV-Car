"""Gateway exploration ownership tests without a running ROS graph."""

import ast
from collections import deque
from concurrent.futures import Future
import math
from pathlib import Path
from threading import RLock
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.exploration import ExplorationRun
from vehicle_dashboard_gateway.frontier import GridSnapshot, Viewpoint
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
        'Any': object,
        'Future': Future,
        'math': math,
        'time': SimpleNamespace(monotonic=lambda: now[0]),
        'Bool': SimpleNamespace,
        'PoseStamped': FakePoseStamped,
        'NavigateToPose': SimpleNamespace(Goal=FakeGoal),
        'GoalStatus': SimpleNamespace(
            STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6,
        ),
        'ExplorationRun': ExplorationRun,
        'GridSnapshot': GridSnapshot,
        'Viewpoint': Viewpoint,
        'select_viewpoint': lambda *_: SimpleNamespace(
            viewpoint=Viewpoint(1.5, 1.5, 0.0), outcome='candidate',
            remaining_frontiers=2,
        ),
        'is_valid_viewpoint': lambda *_: True,
        'occupancy_grid_payload': __import__(
            'vehicle_dashboard_gateway.frames', fromlist=['occupancy_grid_payload'],
        ).occupancy_grid_payload,
        'EXPLORATION_MAP_MAX_AGE': 3.0,
        'EXPLORATION_SCAN_MAX_AGE': 1.5,
        'EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS': 100_000_000,
        'EXPLORATION_NAV2_LIFECYCLE_NODES': (
            'controller_server', 'smoother_server', 'planner_server', 'route_server',
            'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
            'waypoint_follower', 'docking_server',
        ),
    }
    exec(compile(ast.fix_missing_locations(tree), str(SOURCE), 'exec'), scope)
    cls = scope['DashboardGateway']
    node = cls.__new__(cls)
    node.__dict__.update(
        _mode='simulation', drive_mode='auto', _lock=RLock(), _commands=deque(),
        _explore_enabled=True, _explore_behavior_tree='/trusted/exploration_nav.xml',
        _explore_clearance_m=0.3, _exploration=ExplorationRun(),
        _exploration_session_counter=0, _exploration_goal_futures={},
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
        _motion_pending=set(), _mode_canceled_goals=set(), _return_start=None,
        _stop_needed=False, _navigate=action,
        _teleop=TeleopSafety(gate=RosFreshnessGate()),
        _web=SimpleNamespace(has_clients=True), _controller_active=True,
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
        get_logger=lambda: SimpleNamespace(
            warning=lambda _: None, error=lambda _: None, info=lambda _: None,
        ),
    )
    for method in (
        '_handle_command', '_control_tick', '_send_navigation_goal',
        '_on_goal_response', '_on_nav_result', '_motion_response', '_on_map',
        '_change_drive_mode', '_extra_messages', '_supervise_exploration',
        '_exploration_grid', '_exploration_readiness_error',
        '_nav2_lifecycle_ready',
        '_invalidate_exploration', '_request_exploration_goal_cancel',
        '_on_exploration_cancel_response',
    ):
        if hasattr(cls, method):
            setattr(node, method, getattr(cls, method).__get__(node))
    node._gateway_globals = scope
    return node


def command(gateway, kind, **fields):
    return gateway._handle_command(
        {'type': kind, 'requestId': f'test-{kind}', **fields}, Future(),
    )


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


def test_exploration_owns_single_internal_nav_goal_and_blocks_click_goals(gateway):
    assert command(gateway, 'start_exploration') == {}

    gateway._control_tick()

    assert len(gateway.sent) == 1
    assert gateway.sent[0].behavior_tree == '/trusted/exploration_nav.xml'
    assert gateway._exploration_remaining_frontiers == 2
    assert command(gateway, 'start_exploration')['error']
    assert command(gateway, 'navigate_goal', x=2.0, y=2.0, yaw=0.0)['error']
    assert len(gateway.sent) == 1


def test_cancel_before_acceptance_cancels_late_goal_and_never_restarts(gateway):
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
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
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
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
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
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

    assert gateway._exploration.session_id == 1
    assert gateway._exploration.state == 'running'
    assert len(gateway.sent) == 2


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


def test_failed_goal_retries_an_alternate_viewpoint(gateway):
    gateway._gateway_globals['select_viewpoint'] = lambda _, __, ___, attempted: SimpleNamespace(
        viewpoint=Viewpoint(1.5 + len(attempted), 1.5, 0.0), outcome='candidate',
    )
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
    pending = gateway.action_futures[0]
    result = Future()
    handle = SimpleNamespace(
        accepted=True, get_result_async=lambda: result,
        cancel_goal_async=lambda: Future(),
    )
    pending.set_result(handle)
    result.set_result(SimpleNamespace(status=6))

    gateway._control_tick()

    assert len(gateway.sent) == 2
    assert gateway.sent[0].pose.pose.position.x == pytest.approx(1.5)
    assert gateway.sent[1].pose.pose.position.x == pytest.approx(2.5)


def test_successful_goal_waits_for_new_map_reception_even_when_content_is_same(gateway):
    assert command(gateway, 'start_exploration') == {}
    gateway._control_tick()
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
            'canPause': False, 'canResume': False, 'currentGoal': None,
            'discoveredAreaM2': 1.0, 'elapsedSeconds': 0.0,
            'remainingReachableFrontiers': None,
        },
    }]
    gateway._explore_enabled = False
    assert gateway._extra_messages() == []
