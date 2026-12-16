# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Verify the real profile has one supervised, terminally cancelable Nav2 path."""

from concurrent.futures import Future
import time
from types import SimpleNamespace

import pytest


@pytest.fixture
def lane(tmp_path):
    """Use ROS message types and supervisor methods but no hardware or timers."""
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from geometry_msgs.msg import Twist
    from vehicle_robot_link.collision_authority import GoalFence
    from nav2_msgs.action import NavigateToPose
    from vehicle_robot_link.nav_supervisor import _Goal, NavSupervisor

    sent, commands, cancels, terminal, events = [], [], [], [], []
    result = Future()

    def send(request, **_):
        sent.append((request, Future()))
        return sent[-1][1]

    warnings = []
    def publish(command):
        commands.append(command)
        events.append('zero')

    def cancel():
        cancels.append(True)
        events.append('cancel')

    def warning(message):
        warnings.append(message)
        events.append('log')

    node = SimpleNamespace(
        _goal=None, _present_until=time.monotonic() + 20.0,
        _goal_epoch_id='', _goal_epoch_generation=0, _goal_epoch_active=False,
        _goal_epoch_pub=None,
        _drive={'armed': True, 'linked': True, 'loss': 0., 'stop_reason': 'none'},
        _drive_at=time.monotonic(), _degraded_since=None, _link_fault=False,
        _collision_blocked=False, _disarm_pending=None, _disarm_sent_at=float('-inf'),
        _disarm_next_at=float('-inf'),
        _collision=SimpleNamespace(sample=None),
        _downstream=SimpleNamespace(send_goal_async=send),
        _smoother_verified=SimpleNamespace(publish=lambda _command: None),
        _publish_velocity=publish, _fence=GoalFence(tmp_path / "goal"),
        _current_authority=lambda: ("monitor", 0),
        _navigation_missing=lambda **_: (),
        get_logger=lambda: SimpleNamespace(warning=warning),
        get_publishers_info_by_topic=lambda topic: [
            SimpleNamespace(node_name=('nav_supervisor' if topic.endswith('controller_verified')
                                       else 'velocity_smoother'), endpoint_gid=b'smoother-writer'),
        ],
    )
    for name in (
        '_evaluate', '_admission_blocker', '_admit_goal', '_send', '_on_accepted', '_on_result',
        '_finish_goal', '_stop_goal', '_cancel_upstream', '_on_velocity', '_stop',
        '_retry_disarm', '_smoother_writer_identity', '_collision_state', '_drive_state_detail', '_warn',
        '_goal_uuid', '_log_goal_stop', '_log_goal_result',
        '_verified_writer_unique',
        '_publish_goal_epoch', '_set_goal_epoch', '_activate_goal_epoch',
        '_revoke_goal_epoch', '_request_goal_smoother_zero',
        '_on_controller_velocity_with_info', '_controller_writer_identity',
    ):
        setattr(node, name, getattr(NavSupervisor, name).__get__(node))
    node._goal_uuid = NavSupervisor._goal_uuid
    def terminal_abort():
        terminal.append('aborted')
        events.append('terminal')

    def terminal_success():
        terminal.append('succeeded')
        events.append('terminal')

    client = SimpleNamespace(
        goal_id=SimpleNamespace(uuid=list(range(16))),
        is_cancel_requested=False, abort=terminal_abort, succeed=terminal_success,
    )
    goal = _Goal(dashboard=client, result=Future())
    request = NavigateToPose.Goal()
    node._send(goal, request)
    # Isolate downstream authority checks from the real smoother drain barrier;
    # the native smoother graph test verifies that transition end to end.
    goal.smoother_zero_barrier_seen = True
    assert len(sent) == 1
    handle = SimpleNamespace(
        accepted=True, cancel_goal_async=cancel,
        get_result_async=lambda: result,
    )
    velocity = Twist()
    velocity.linear.x = 0.25
    return SimpleNamespace(
        node=node, goal=goal, request=request, handle=handle, sent=sent, commands=commands,
        cancels=cancels, terminal=terminal, result=result, velocity=velocity,
        warnings=warnings, events=events,
    )


def test_bridge_has_no_legacy_return_home_subscription(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from vehicle_robot_link import drive_bridge

    monkeypatch.setattr(drive_bridge, 'read_secret', lambda _: b'test')
    monkeypatch.setattr(drive_bridge, 'DriveSession', lambda *_: SimpleNamespace(close=lambda: None))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    rclpy.init(args=['--ros-args', '-p', 'single_goal:=false'], domain_id=181)
    try:
        node = drive_bridge.DriveBridge()
        try:
            topics = {sub.topic_name for sub in node.subscriptions}
            assert '/cmd_vel' in topics
            assert '/robot/drive/auto' in topics
            assert '/robot/return_home_state' not in topics
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_single_goal_bridge_accepts_only_verified_navigation_and_honors_gateway_stop(
    monkeypatch,
):
    rclpy = pytest.importorskip('rclpy')
    from geometry_msgs.msg import Twist
    from vehicle_operator_interfaces.msg import CollisionSample, GoalEpoch, GuardedVelocity
    from vehicle_robot_link import drive_bridge

    commands = []
    now = [10.0]
    monkeypatch.setattr(drive_bridge, 'read_secret', lambda _: b'test')
    monkeypatch.setattr(drive_bridge, 'DriveSession', lambda *_: SimpleNamespace(
        set_command=lambda *args: commands.append(args), close=lambda: None,
    ))
    monkeypatch.setattr(drive_bridge.time, 'monotonic', lambda: now[0])
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    rclpy.init(args=['--ros-args', '-p', 'single_goal:=true'], domain_id=181)
    try:
        node = drive_bridge.DriveBridge()
        try:
            subs = {sub.topic_name: sub.callback for sub in node.subscriptions}
            assert '/cmd_vel' not in subs and '/cmd_vel_teleop' not in subs
            assert '/robot/return_home_state' not in subs
            assert '/cmd_vel_navigation' not in subs
            assert '/robot/nav2/cmd_vel_navigation_verified' not in subs
            drive = node._on_verified_goal_velocity
            stop = subs['/cmd_vel_dashboard']
            node._goal_epoch_tracker.observe(
                GoalEpoch(goal_id='', generation=0, active=False),
                b'nav-supervisor-gid',
            )
            node._goal_epoch_tracker.observe(
                GoalEpoch(goal_id='unit-goal', generation=1, active=True),
                b'nav-supervisor-gid',
            )
            node._goal_output_writer_gid = b'collision-monitor-gid'
            node._verified_goal_writer = lambda gid: gid == b'collision-monitor-gid'
            cmd = Twist()
            cmd.linear.x = 0.2

            def send(sequence):
                envelope = GuardedVelocity(
                    goal_id='unit-goal', goal_generation=1,
                    sample=CollisionSample(
                        instance='monitor', sequence=sequence,
                        steady_ns=time.monotonic_ns(), clear=True,
                    ),
                    velocity=cmd,
                )
                drive(envelope, SimpleNamespace(
                    publisher_gid=b'collision-monitor-gid',
                    source_timestamp=time.time_ns(),
                ))

            send(1)
            stop(cmd)
            now[0] += 0.4
            send(2)
            assert commands == [(0.2, 0., 0.), (0., 0., 0.)]
            now[0] += 0.11
            send(3)
            assert commands[-1] == (0.2, 0., 0.)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_supervisor_waits_for_navigator_before_polling_managed_servers():
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    polls = []
    client = SimpleNamespace(service_is_ready=lambda: polls.append('poll') or False)
    node = SimpleNamespace(
        _downstream=SimpleNamespace(server_is_ready=lambda: False),
        _lifecycle_clients={'collision_monitor': client, 'bt_navigator': client},
        _lifecycle_pending={}, _lifecycle_states={},
    )
    node._lifecycle_active = NavSupervisor._lifecycle_active.__get__(node)
    NavSupervisor._poll_lifecycle(node)
    assert not polls
    node._downstream.server_is_ready = lambda: True
    NavSupervisor._poll_lifecycle(node)
    assert len(polls) == 1
    node._lifecycle_states['bt_navigator'] = (True, time.monotonic())
    polls.clear()
    NavSupervisor._poll_lifecycle(node)
    assert len(polls) == 2


def test_controller_command_waits_for_fresh_smoother_zero_barrier(lane):
    smoother_inputs = []
    lane.node._smoother_verified.publish = smoother_inputs.append
    lane.node._controller_writer_identity = lambda: b'controller'
    lane.goal.handle = lane.handle
    lane.goal.smoother_zero_barrier_seen = False
    lane.goal.smoother_barrier_next_at = float('-inf')

    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'controller',
    })

    assert lane.goal.controller_output_started
    assert smoother_inputs
    assert all(
        all(value == 0.0 for value in (
            item.velocity.linear.x, item.velocity.linear.y, item.velocity.linear.z,
            item.velocity.angular.x, item.velocity.angular.y, item.velocity.angular.z,
        ))
        for item in smoother_inputs
    )

    lane.goal.smoother_zero_barrier_seen = True
    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'controller',
    })
    assert smoother_inputs[-1].velocity.linear.x == 0.25
    assert smoother_inputs[-1].goal_id == lane.goal.goal_id
    assert smoother_inputs[-1].goal_generation == lane.goal.goal_generation


def test_operator_loss_never_dispatches_home(lane):
    """An armed, healthy drive link does not replace operator presence."""
    from rclpy.action import GoalResponse

    lane.sent[0][1].set_result(lane.handle)
    lane.node._controller_writer_identity = lambda: b'controller'
    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'controller',
    })
    lane.node._on_velocity(lane.velocity, {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother-writer',
    })
    assert lane.commands[-1].linear.x == 0.25
    lane.node._present_until = float('-inf')
    lane.node._evaluate()
    lane.node._on_velocity(lane.velocity)
    assert lane.cancels == [True]
    assert len(lane.sent) == 1
    assert lane.commands[-1].linear.x == 0.0
    assert lane.node._admit_goal(lane.request) == GoalResponse.REJECT


def test_late_goal_after_stop_is_canceled_and_cannot_publish_motion(lane):
    """Cancel reaches the backend even when acceptance arrives after STOP."""
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import GoalResponse
    from std_srvs.srv import Trigger

    assert lane.node._stop(Trigger.Request(), Trigger.Response()).success
    lane.sent[0][1].set_result(lane.handle)
    assert lane.cancels == [True]
    lane.node._on_velocity(lane.velocity)
    assert lane.commands[-1].linear.x == 0.0
    assert lane.node._admit_goal(lane.request) == GoalResponse.REJECT
    lane.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=NavigateToPose.Result(),
    ))
    assert lane.terminal == ['aborted']
    assert sum('nav_supervisor_goal_stop' in message for message in lane.warnings) == 1
    assert not any('nav_supervisor_goal_result' in message for message in lane.warnings)
    lane.node._on_velocity(lane.velocity)
    assert lane.commands[-1].linear.x == 0.0
    assert len(lane.sent) == 1


def test_terminal_goal_holds_fence_until_ordered_fresh_smoother_zero(lane):
    """Do not let old smoother velocity cross directly into an accepted next goal."""
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose

    lane.sent[0][1].set_result(lane.handle)
    lane.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=NavigateToPose.Result(),
    ))
    assert lane.node._handoff_pending
    assert lane.node._fence.path.exists()

    lane.node._on_velocity(lane.velocity, {'source_timestamp': lane.node._handoff_barrier_ns + 1})
    assert lane.commands[-1].linear.x == 0.0
    assert lane.node._handoff_pending

    lane.node._on_velocity(Twist(), {'source_timestamp': lane.node._handoff_barrier_ns - 1})
    assert lane.node._handoff_pending
    assert lane.node._fence.path.exists()

    for metadata in (
        {'source_timestamp': time.time_ns()},
        {'source_timestamp': time.time_ns(), 'publisher_gid': b'wrong-writer'},
    ):
        lane.node._on_velocity(Twist(), metadata)
        assert lane.node._handoff_pending
        assert lane.node._fence.path.exists()

    lane.node._on_velocity(Twist(), {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother-writer',
    })
    assert not lane.node._handoff_pending
    assert not lane.node._fence.path.exists()



def test_terminal_handoff_recovers_with_fresh_zero_from_replacement(lane):
    """Rebind only after terminal Nav2 and an observed sole replacement."""
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose

    lane.sent[0][1].set_result(lane.handle)
    lane.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED, result=NavigateToPose.Result(),
    ))
    node = lane.node
    new_writer = b'replacement-writer'
    peers = [
        SimpleNamespace(node_name='velocity_smoother', endpoint_gid=b'smoother-writer'),
        SimpleNamespace(node_name='velocity_smoother', endpoint_gid=new_writer),
    ]
    node.get_publishers_info_by_topic = lambda _: peers

    def sample(velocity, writer, stamp=None):
        node._on_velocity(velocity, {
            'publisher_gid': writer,
            'source_timestamp': time.time_ns() if stamp is None else stamp,
        })
        assert lane.commands[-1].linear.x == 0.0

    sample(Twist(), new_writer)
    assert node._handoff_pending and node._fence.path.exists()
    peers.pop(0)
    sample(Twist(), new_writer)
    assert node._handoff_pending and node._fence.path.exists()
    sample(Twist(), b'smoother-writer')
    sample(Twist(), new_writer, node._handoff_barrier_ns - 1)
    sample(lane.velocity, new_writer)
    assert node._handoff_pending and node._fence.path.exists()

    sample(Twist(), new_writer)
    assert not node._handoff_pending
    assert not node._fence.path.exists()
    assert len(lane.sent) == 1  # Cannot resubmit the old goal.

def test_replacement_zero_cannot_release_unconfirmed_backend_fence(lane):
    from geometry_msgs.msg import Twist

    lane.sent[0][1].set_result(lane.handle)
    lane.result.set_exception(RuntimeError('lost backend result'))
    node = lane.node
    assert node._handoff_pending and node._fence.path.exists()

    new_writer = b'replacement-writer'
    node.get_publishers_info_by_topic = lambda _: [
        SimpleNamespace(node_name='velocity_smoother', endpoint_gid=new_writer),
    ]
    for _ in range(2):
        node._on_velocity(Twist(), {
            'publisher_gid': new_writer, 'source_timestamp': time.time_ns(),
        })
    assert node._handoff_pending and node._fence.path.exists()
    assert node._handoff_writer == b'smoother-writer'
    assert len(lane.sent) == 1


def test_fault_recovery_never_resends_goal(lane):
    """Loss of collision authority cancels the outstanding goal permanently."""
    lane.sent[0][1].set_result(lane.handle)
    lane.node._collision_blocked = True
    lane.node._current_authority = lambda: None
    lane.node._evaluate()
    lane.node._collision_blocked = False
    lane.node._evaluate()
    lane.node._on_velocity(lane.velocity)
    assert lane.cancels == [True]
    assert len(lane.sent) == 1
    assert lane.commands[-1].linear.x == 0.0


def test_goal_rejection_reports_expired_operator_lease_without_changing_decision(lane):
    from rclpy.action import GoalResponse

    lane.node._goal = None
    lane.node._present_until = float('-inf')

    assert lane.node._admit_goal(lane.request) == GoalResponse.REJECT
    assert lane.warnings == ['Navigation goal rejected: operator lease expired']


def test_operator_lease_stop_logs_once_after_zero_and_cancel(lane, monkeypatch):
    from vehicle_robot_link import nav_supervisor

    monkeypatch.setattr(nav_supervisor.time, 'monotonic_ns', lambda: 123456789)
    lane.node._present_until = float('-inf')
    lane.goal.handle = lane.handle

    lane.node._evaluate()
    lane.node._evaluate()

    assert lane.cancels == [True]
    assert lane.events == ['zero', 'cancel', 'log']
    assert len(lane.warnings) == 1
    assert lane.warnings[0].startswith('nav_supervisor_goal_stop steady_ns=123456789 ')
    assert 'goal_uuid=000102030405060708090a0b0c0d0e0f' in lane.warnings[0]
    assert 'reason=operator_lease_expired' in lane.warnings[0]


def test_supervisor_stop_reason_preserves_evaluate_precedence(lane):
    lane.node._present_until = float('-inf')
    lane.node._drive_at = float('-inf')
    lane.node._link_fault = True
    lane.node._confirmed_until_ns = 0
    lane.node._collision_blocked = True
    lane.node._retry_disarm = lambda _: None
    lane.node._navigation_missing = lambda **_: pytest.fail('Readiness checked too early')
    lane.goal.handle = lane.handle

    lane.node._evaluate()

    assert len(lane.warnings) == 1
    assert 'reason=drive_state_stale' in lane.warnings[0]


def test_supervisor_stop_reason_includes_readiness_messages(lane):
    lane.node._navigation_missing = lambda **_: ('fresh usable LiDAR scan', 'Auto lock is not active')
    lane.goal.handle = lane.handle

    lane.node._evaluate()

    assert lane.cancels == [True]
    assert 'reason=navigation_readiness_lost' in lane.warnings[0]
    assert "fresh usable LiDAR scan; Auto lock is not active" in lane.warnings[0]


def test_supervisor_logger_failure_does_not_interrupt_zero_or_cancel(lane):
    def fail_warning(_):
        raise RuntimeError('logger stopped')

    lane.node.get_logger = lambda: SimpleNamespace(warning=fail_warning)
    lane.node._present_until = float('-inf')
    lane.goal.handle = lane.handle

    lane.node._evaluate()

    assert lane.goal.cancel
    assert lane.cancels == [True]
    assert lane.commands[-1].linear.x == 0.0


def test_lifecycle_readiness_preserves_real_samples_when_republished_or_unavailable():
    import json

    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from vehicle_robot_link.nav_supervisor import NavSupervisor, SINGLE_GOAL_NODES

    published = []
    node = object.__new__(NavSupervisor)
    available = True
    node._downstream = SimpleNamespace(server_is_ready=lambda: available)
    node._lifecycle_readiness_pub = SimpleNamespace(publish=published.append)
    node._admission_blocker = lambda: ''
    node._link_fault = False
    node._collision_state = lambda: (False, None, None)
    node._present_until = time.monotonic() + 5.0
    node._navigation_missing = lambda **kw: ('fresh hardware status',) if kw == {
        'require_auto_locked': False, 'pre_start': True,
    } else ()
    node._lifecycle_states = {
        'controller_server': (True, 52.0),
        'planner_server': (False, 55.0),  # Poll failure, not a new sample.
        'slam_toolbox': (True, 53.0),
    }
    node._lifecycle_sampled_at = {'controller_server': 52.0, 'planner_server': 51.0}

    node._publish_lifecycle_readiness()
    initial = json.loads(published[-1].data)
    assert initial['version'] == 1
    assert initial['start_blocker'] == 'fresh hardware status'
    assert initial['checked_at'] > 0
    assert initial['execution_ready'] is False
    assert initial['motion_ready'] is False
    assert initial['preparation_ready'] is False
    assert set(initial['nodes']) == set(SINGLE_GOAL_NODES)
    assert initial['nodes']['controller_server'] == {
        'active': True, 'sampled_at_monotonic': 52.0,
    }
    assert initial['nodes']['planner_server'] == {
        'active': False, 'sampled_at_monotonic': 51.0,
    }
    assert initial['nodes']['bt_navigator'] == {
        'active': False, 'sampled_at_monotonic': None,
    }
    node._publish_lifecycle_readiness()
    assert json.loads(published[-1].data)['nodes'] == initial['nodes']

    available = False
    node._poll_lifecycle = lambda: None
    node._lifecycle_tick()
    lost = json.loads(published[-1].data)
    assert all(not sample['active'] for sample in lost['nodes'].values())
    for name, sample in lost['nodes'].items():
        assert sample['sampled_at_monotonic'] == initial['nodes'][name]['sampled_at_monotonic']


def test_motion_readiness_requires_active_goal_fresh_collision_and_navigation_proof():
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from vehicle_robot_link.collision_authority import CollisionAuthority
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    node = object.__new__(NavSupervisor)
    node._goal = SimpleNamespace(
        cancel=False, handle=object(), authority=('test-monitor', 8),
        output_timeout=lambda _now: None,
    )
    node._link_fault = False
    node._present_until = time.monotonic() + 5.0
    node._navigation_missing = lambda **_kw: ()
    node._collision = CollisionAuthority()
    now_ns = time.monotonic_ns()
    node._collision.observe(SimpleNamespace(
        instance='test-monitor', stop_epoch=8, steady_ns=now_ns,
        sequence=1, clear=True,
    ), now_ns)

    assert node._motion_ready(now=time.monotonic())
    node._goal.cancel = True
    assert not node._motion_ready(now=time.monotonic())
    node._goal.cancel = False
    node._navigation_missing = lambda **_kw: ('fresh scan',)
    assert not node._motion_ready(now=time.monotonic())


def test_lifecycle_readiness_preserves_timestamp_after_failed_get_state(monkeypatch):
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from lifecycle_msgs.msg import State
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    name = 'controller_server'
    valid = Future()
    valid.set_result(SimpleNamespace(current_state=SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE)))
    node = SimpleNamespace(
        _lifecycle_pending={name: valid}, _lifecycle_pending_at={name: 49.75},
        _lifecycle_states={}, _lifecycle_sampled_at={},
    )
    monkeypatch.setattr(time, 'monotonic', lambda: 50.0)
    NavSupervisor._on_lifecycle_state(node, name, valid)
    assert node._lifecycle_states[name] == (True, 49.75)
    assert node._lifecycle_sampled_at[name] == 49.75

    failed = Future()
    failed.set_exception(RuntimeError('lost GetState response'))
    node._lifecycle_pending[name] = failed
    node._lifecycle_pending_at[name] = 50.75
    monkeypatch.setattr(time, 'monotonic', lambda: 51.0)
    NavSupervisor._on_lifecycle_state(node, name, failed)
    assert node._lifecycle_states[name] == (False, 51.0)
    assert node._lifecycle_sampled_at[name] == 49.75


@pytest.mark.parametrize(('name', 'age'), [
    ('controller_server', 1.25), ('controller_server', 1.8), ('slam_toolbox', 1.8),
])
def test_delayed_active_response_cannot_make_readiness_fresh(monkeypatch, name, age):
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from lifecycle_msgs.msg import State
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    now = 50.0
    previous = 47.0
    delayed = Future()
    delayed.set_result(SimpleNamespace(current_state=SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE)))
    node = SimpleNamespace(
        _lifecycle_pending={name: delayed}, _lifecycle_pending_at={name: now - age},
        _lifecycle_states={name: (True, previous)}, _lifecycle_sampled_at={name: previous},
    )
    monkeypatch.setattr(time, 'monotonic', lambda: now)
    NavSupervisor._on_lifecycle_state(node, name, delayed)
    assert not NavSupervisor._lifecycle_active(node, {name})
    assert node._lifecycle_sampled_at[name] == previous
    assert name not in node._lifecycle_pending
    assert name not in node._lifecycle_pending_at


def test_active_controller_output_timeout_cancels_goal_after_first_command(lane, monkeypatch):
    from vehicle_robot_link import nav_supervisor

    now = [10.0]
    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    lane.node._present_until = 100.0
    lane.node._drive_at = now[0] + 0.5
    lane.node._navigation_missing = lambda **_: ()
    lane.goal.handle = lane.handle
    lane.goal.controller_output_started = True
    lane.goal.controller_output_at = now[0]
    now[0] += 1.01

    lane.node._evaluate()

    assert lane.goal.cancel
    assert lane.cancels == [True]
    assert 'reason=controller_output_timeout' in lane.warnings[0]


def test_controller_gap_cannot_resume_before_watchdog_tick(lane, monkeypatch):
    from vehicle_robot_link import nav_supervisor
    now = [10.0]
    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    lane.goal.handle = lane.handle
    lane.node._controller_writer_identity = lambda: b'controller'
    info = {'source_timestamp': time.time_ns(), 'publisher_gid': b'controller'}
    lane.node._on_controller_velocity_with_info(lane.velocity, info)
    assert lane.goal.controller_output_started
    now[0] += 1.01
    info['source_timestamp'] = time.time_ns()
    lane.node._on_controller_velocity_with_info(lane.velocity, info)
    lane.node._on_velocity(lane.velocity)
    assert lane.goal.cancel
    assert lane.cancels == [True]
    assert lane.commands[-1].linear.x == 0.0


def test_old_or_wrong_controller_sample_does_not_start_motion(lane):
    lane.goal.handle = lane.handle
    lane.node._controller_writer_identity = lambda: b'controller'
    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'other',
    })
    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': time.time_ns() - 2_000_000_000, 'publisher_gid': b'controller',
    })
    lane.node._on_velocity(lane.velocity)
    assert not lane.goal.controller_output_started
    assert lane.commands[-1].linear.x == 0.0


def test_delayed_controller_sample_does_not_extend_its_lifetime(lane, monkeypatch):
    from vehicle_robot_link import nav_supervisor

    now = [10.0]
    wall_ns = [20_000_000_000]
    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(nav_supervisor.time, 'time_ns', lambda: wall_ns[0])
    lane.goal.handle = lane.handle
    lane.goal.controller_start_timestamp_ns = wall_ns[0] - 2_000_000_000
    lane.node._controller_writer_identity = lambda: b'controller'
    lane.node._on_controller_velocity_with_info(lane.velocity, {
        'source_timestamp': wall_ns[0] - 900_000_000, 'publisher_gid': b'controller',
    })
    assert lane.goal.controller_output_started
    now[0] += 0.15
    wall_ns[0] += 150_000_000
    lane.node._on_velocity(lane.velocity, {
        'source_timestamp': wall_ns[0], 'publisher_gid': b'smoother-writer',
    })
    assert lane.goal.cancel
    assert lane.cancels == [True]
    assert lane.commands[-1].linear.x == 0.0


def test_delayed_smoother_sample_does_not_extend_its_lifetime(lane, monkeypatch):
    from vehicle_robot_link import nav_supervisor

    now = [10.0]
    wall_ns = [20_000_000_000]
    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(nav_supervisor.time, 'time_ns', lambda: wall_ns[0])
    lane.node._present_until = 100.0
    lane.goal.handle = lane.handle
    lane.goal.controller_output_started = True
    lane.goal.controller_output_at = now[0]
    lane.goal.controller_start_timestamp_ns = wall_ns[0] - 2_000_000_000
    lane.node._on_velocity(lane.velocity, {
        'source_timestamp': wall_ns[0] - 900_000_000, 'publisher_gid': b'smoother-writer',
    })
    now[0] += 0.15
    wall_ns[0] += 150_000_000
    lane.node._on_velocity(lane.velocity, {
        'source_timestamp': wall_ns[0], 'publisher_gid': b'smoother-writer',
    })
    assert lane.goal.cancel
    assert lane.cancels == [True]
    assert lane.commands[-1].linear.x == 0.0


def test_compute_path_wait_and_smoother_zero_do_not_start_controller_timeout(
    lane, monkeypatch,
):
    from geometry_msgs.msg import Twist
    from vehicle_robot_link import nav_supervisor

    now = [60.0]
    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    lane.node._present_until = 100.0
    lane.node._drive_at = now[0]
    lane.goal.handle = lane.handle
    lane.node._on_velocity(
        Twist(), {'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother'},
    )
    now[0] += 30.0
    lane.node._drive_at = now[0]

    lane.node._evaluate()

    assert not getattr(lane.goal, 'controller_output_started', False)
    assert not lane.goal.cancel
    assert not lane.cancels


@pytest.mark.parametrize('sample, authority, expected', [
    (SimpleNamespace(instance='monitor', stop_epoch=0, steady_ns=99_000_000, clear=False),
     None, 'collision_sample_blocked'),
    (SimpleNamespace(instance='monitor', stop_epoch=0, steady_ns=-200_000_000, clear=True),
     None, 'collision_sample_stale'),
    (SimpleNamespace(instance='monitor', stop_epoch=0, steady_ns=99_000_000, clear=True),
     ('monitor', 1), 'collision_authority_changed'),
])
def test_collision_authority_stop_classification(lane, monkeypatch, sample, authority, expected):
    from vehicle_robot_link import nav_supervisor

    monkeypatch.setattr(nav_supervisor.time, 'monotonic_ns', lambda: 100_000_000)
    lane.node._collision.sample = sample
    lane.node._current_authority = lambda: authority
    lane.goal.authority = ('monitor', 0)

    blocked, reason, detail = lane.node._collision_state()

    assert blocked
    assert reason == expected
    if reason == 'collision_sample_stale':
        assert 'age_ms=300.0' in detail


def test_nav2_result_is_logged_after_terminal_actions(lane):
    from action_msgs.msg import GoalStatus

    lane.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=SimpleNamespace(error_code=0),
    ))

    lane.node._on_result(lane.goal, lane.result)

    assert lane.terminal == ['succeeded']
    assert lane.events[-3:] == ['zero', 'terminal', 'log']
    assert len(lane.warnings) == 1
    assert lane.warnings[0].startswith('nav_supervisor_goal_result ')
    assert 'status=4' in lane.warnings[0]
    assert 'error_code=0' in lane.warnings[0]


def test_link_fault_retries_disarm_until_fresh_linked_ack(lane, monkeypatch):
    """Unavailable, stale, or unsuccessful service must not consume disarm."""
    from vehicle_robot_link import nav_supervisor

    now = [10.0]
    service = {'ready': False}
    calls = []

    def call(_):
        calls.append(Future())
        return calls[-1]

    monkeypatch.setattr(nav_supervisor.time, 'monotonic', lambda: now[0])
    lane.node._drive['loss'] = 0.4
    lane.node._degraded_since = 6.0
    lane.node._drive_at = now[0]
    lane.node._disarm = SimpleNamespace(
        service_is_ready=lambda: service['ready'], call_async=call,
    )
    lane.node._evaluate()
    assert lane.node._link_fault and not calls
    assert lane.goal.cancel
    now[0] += 0.2
    service['ready'] = True
    lane.node._evaluate()
    assert len(calls) == 1
    lane.node._evaluate()
    assert len(calls) == 1

    # The first response failed, then feedback goes stale. Neither clears the latch.
    calls[0].set_result(SimpleNamespace(fault_id=lane.node._fault_id, valid_until_ns=0))
    assert lane.node._link_fault
    now[0] += 1.2
    lane.node._evaluate()
    assert len(calls) == 2 and lane.node._link_fault
    lane.node._drive = {'linked': False, 'armed': False}
    lane.node._drive_at = now[0]
    lane.node._evaluate()
    assert lane.node._link_fault

    # A non-answer times out and is replaced, but drive remains locked.
    now[0] += 1.2
    lane.node._evaluate()
    assert calls[1].cancelled()
    assert len(calls) == 3 and lane.node._link_fault
    lane.node._drive = {'linked': True, 'armed': False, 'stop_reason': 'operator_stop',
                        'state_age_s': 0.05}
    calls[2].set_result(SimpleNamespace(fault_id=lane.node._fault_id,
                                        valid_until_ns=time.monotonic_ns() + 100000000))
    lane.node._drive_at = now[0]
    lane.node._evaluate()
    assert not lane.node._link_fault


def test_disarmed_drive_callback_requires_matching_bridge_evidence(lane):
    import json
    from std_msgs.msg import String
    from vehicle_robot_link.nav_supervisor import NavSupervisor
    from vehicle_operator_interfaces.srv import ConfirmDisarm

    node = lane.node
    node._on_drive = NavSupervisor._on_drive.__get__(node)
    node._link_fault = True
    node._fault_id = time.monotonic_ns()
    node._confirmed_until_ns = 0
    node._disarm = SimpleNamespace(service_is_ready=lambda: False)
    drive = dict(version=3, linked=True, armed=False, motion_enabled=False, auto_locked=False,
                 lease_age_ms=20, stop_reason='operator_stop', rtt_ms_p95=None, loss=0.1,
                 state_age_s=0.05, boot_id=17, control_source='rviz', ps4_receiver_ready=True,
                 ps4_connected=False, ps4_active=False)
    msg = String(data=json.dumps(drive))
    node._on_drive(msg)
    assert node._drive == drive and node._link_fault

    def reply(fault, expires):
        pending = Future()
        pending.set_result(ConfirmDisarm.Response(fault_id=fault, valid_until_ns=expires))
        node._disarm_pending = pending
        node._on_drive(msg)

    reply(node._fault_id - 1, time.monotonic_ns() + 100000000)
    assert node._link_fault
    reply(node._fault_id, time.monotonic_ns() - 1)
    assert node._link_fault
    reply(node._fault_id, time.monotonic_ns() + 100000000)
    assert not node._link_fault
    assert lane.goal.cancel

def test_prepare_shutdown_waits_for_terminal_result_and_fresh_zero(lane):
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import GoalResponse
    from std_srvs.srv import Trigger
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    node = lane.node
    prepare = NavSupervisor._prepare_shutdown.__get__(node)
    assert not prepare(Trigger.Request(), Trigger.Response()).success
    assert lane.commands[-1].linear.x == 0.0
    deadline = node._shutdown_deadline
    lane.sent[0][1].set_result(lane.handle)
    assert lane.cancels == [True]
    lane.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_CANCELED, result=NavigateToPose.Result(),
    ))
    node._drive.update(armed=False, motion_enabled=False, ps4_active=False, state_age_s=0.0)
    node._drive_at = time.monotonic()
    node._shutdown_disarm_sample_ns = time.monotonic_ns()
    assert not prepare(Trigger.Request(), Trigger.Response()).success
    assert node._shutdown_deadline == deadline
    assert node._fence.path.exists()
    node._on_velocity(Twist(), {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother-writer',
    })
    assert prepare(Trigger.Request(), Trigger.Response()).success
    assert not node._fence.path.exists()
    lane.request.pose.header.frame_id = 'map'
    lane.request.pose.pose.orientation.w = 1.0
    assert node._admit_goal(lane.request) == GoalResponse.REJECT
    assert any('shutdown' in warning for warning in lane.warnings)
    assert len(lane.sent) == 1


def test_prepare_shutdown_never_clears_unconfirmed_fence(lane):
    from geometry_msgs.msg import Twist
    from std_srvs.srv import Trigger
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    node = lane.node
    prepare = NavSupervisor._prepare_shutdown.__get__(node)
    lane.sent[0][1].set_result(lane.handle)
    assert not prepare(Trigger.Request(), Trigger.Response()).success
    lane.result.set_exception(RuntimeError('lost backend result'))
    node._on_velocity(Twist(), {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother-writer',
    })
    node._drive.update(armed=False, motion_enabled=False, ps4_active=False, state_age_s=0.0)
    node._drive_at = time.monotonic()
    node._shutdown_deadline = time.monotonic() - 1.0
    response = prepare(Trigger.Request(), Trigger.Response())
    assert not response.success and 'recovery_required' in response.message
    assert node._fence.path.exists()
    assert lane.cancels == [True]
    assert len(lane.sent) == 1

@pytest.mark.parametrize('issue', [
    'stale', 'cached', 'motion', 'ps4', 'unknown_ps4', 'fault', 'missing_age',
])
def test_prepare_shutdown_refuses_insufficient_disarm(lane, issue):
    from std_srvs.srv import Trigger
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    node = lane.node
    # An explicit downstream rejection removes the current fence.
    lane.sent[0][1].set_result(SimpleNamespace(accepted=False))
    prepare = NavSupervisor._prepare_shutdown.__get__(node)
    assert not prepare(Trigger.Request(), Trigger.Response()).success
    node._drive.update(armed=False, linked=True, motion_enabled=False, ps4_active=False,
                       state_age_s=0.0)
    node._drive_at = time.monotonic()
    node._shutdown_disarm_sample_ns = time.monotonic_ns()
    if issue == 'stale':
        node._drive_at -= 0.6
        node._drive['state_age_s'] = 0.5
    elif issue == 'cached':
        # Delivery can be fresh even though the bridge sample predates prepare.
        node._shutdown_disarm_sample_ns = node._shutdown_started_ns - 1
    elif issue == 'motion':
        node._drive['motion_enabled'] = True
    elif issue == 'ps4':
        node._drive['ps4_active'] = True
    elif issue == 'unknown_ps4':
        node._drive['ps4_active'] = None
    elif issue == 'fault':
        node._link_fault = True
    elif issue == 'missing_age':
        node._drive.pop('state_age_s')
    response = prepare(Trigger.Request(), Trigger.Response())
    assert not response.success and 'disarm' in response.message


def test_prepare_shutdown_preserves_marker_owned_by_previous_run(lane):
    from geometry_msgs.msg import Twist
    from std_srvs.srv import Trigger
    from vehicle_robot_link.collision_authority import GoalFence
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    node = lane.node
    node._fence = GoalFence(node._fence.path)
    node._goal = None
    prepare = NavSupervisor._prepare_shutdown.__get__(node)
    assert not prepare(Trigger.Request(), Trigger.Response()).success
    node._drive.update(armed=False, motion_enabled=False, ps4_active=False, state_age_s=0.0)
    node._drive_at = time.monotonic()
    node._on_velocity(Twist(), {
        'source_timestamp': time.time_ns(), 'publisher_gid': b'smoother-writer',
    })
    response = prepare(Trigger.Request(), Trigger.Response())
    assert not response.success and 'previous session fence' in response.message
    assert node._fence.path.exists()
    assert not node._fence.owned


def test_disarm_sample_uses_bridge_clock_and_clears_when_motion_enabled(monkeypatch):
    from types import SimpleNamespace

    pytest.importorskip('rclpy')
    from vehicle_robot_link import drive_bridge

    stamps = []
    statuses = []
    state = dict(linked=True, armed=False, motion_enabled=False,
                 ps4_active=False, state_age_s=0.2)
    bridge = SimpleNamespace(
        _link=SimpleNamespace(status=lambda: state),
        _status=SimpleNamespace(publish=statuses.append),
        _publish_usb_diagnostics=lambda: None,
        _shutdown_disarm=SimpleNamespace(publish=lambda msg: stamps.append(msg.data)),
    )
    monkeypatch.setattr(drive_bridge.time, 'monotonic_ns', lambda: 2_000_000_000)
    drive_bridge.DriveBridge._publish_status(bridge)
    state['motion_enabled'] = True
    drive_bridge.DriveBridge._publish_status(bridge)

    assert stamps == [1_800_000_000, 0]
    assert len(statuses) == 2


@pytest.mark.parametrize('idle', [True, False])
def test_inactive_velocity_only_publishes_zero(lane, idle):
    from geometry_msgs.msg import Twist

    if idle:
        lane.node._goal = None
    else:
        lane.node._goal.cancel = True
    lane.node._collision_state = lambda: pytest.fail('inactive goal cannot forward motion')
    lane.commands.clear()
    lane.node._on_velocity(lane.velocity)
    assert lane.commands == [Twist()]


@pytest.mark.parametrize('signal_name', ['SIGINT', 'SIGTERM'])
def test_main_signal_stops_executor_before_ros_context(monkeypatch, signal_name):
    """A process signal must not invalidate the context during a callback."""
    import signal

    pytest.importorskip('rclpy')
    from rclpy.signals import SignalHandlerOptions
    from vehicle_robot_link import nav_supervisor as supervisor

    calls = []
    handlers = {}
    old_handler = object()

    def install(signum, handler):
        previous = handlers.get(signum, old_handler)
        handlers[signum] = handler
        return previous

    def init(*, args, signal_handler_options=None):
        assert signal_handler_options == SignalHandlerOptions.NO

    def spin_once(*, timeout_sec):
        assert 0 < timeout_sec <= 0.1
        handlers[getattr(signal, signal_name)](getattr(signal, signal_name), None)
        assert not calls

    monkeypatch.setattr(signal, 'signal', install)
    monkeypatch.setattr(supervisor.rclpy, 'init', init)
    monkeypatch.setattr(supervisor.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(
        supervisor.rclpy, 'try_shutdown', lambda: calls.append('context'),
    )
    monkeypatch.setattr(supervisor, 'NavSupervisor', lambda: SimpleNamespace(
        destroy_node=lambda: calls.append('node'),
    ))
    monkeypatch.setattr(supervisor, 'SingleThreadedExecutor', lambda: SimpleNamespace(
        add_node=lambda _: None,
        spin_once=spin_once,
        shutdown=lambda: calls.append('executor'),
    ), raising=False)

    supervisor.main([])

    assert calls == ['executor', 'node', 'context']
    assert handlers[signal.SIGINT] is old_handler
    assert handlers[signal.SIGTERM] is old_handler
