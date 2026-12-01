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

"""Exercise return-home handover with a fake Nav2 action endpoint."""

from concurrent.futures import Future
import math
import time
from types import SimpleNamespace

import pytest

from vehicle_robot_link.return_home import ReturnHomePolicy


@pytest.mark.parametrize('cancel_while_waiting', [False, True])
def test_return_waits_for_old_goal_to_finish_and_never_resumes_it(cancel_while_waiting):
    """A late acceptance of the old goal is canceled before any home goal is sent."""
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from rclpy.time import Time
    from std_srvs.srv import Trigger
    from vehicle_robot_link.return_home_node import _Goal, ReturnHomeNode

    sent, cancels, speeds = [], [], []

    def send(goal, **_):
        completion = Future()
        sent.append((goal, completion))
        return completion

    def cancel():
        cancels.append(True)

    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=True, pose={'x': 1, 'y': 2, 'yaw': 0})
    node = SimpleNamespace(
        _policy=policy,
        _goal=None,
        _velocity=SimpleNamespace(publish=lambda _: None),
        _downstream=SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send),
        _navigation_missing=lambda require_auto_locked: (),
        _publish=lambda: speeds.append(policy.speed_limit),
        get_clock=lambda: SimpleNamespace(now=Time),
    )
    for name in (
        '_send', '_on_accepted', '_on_result', '_finish_goal', '_send_home_if_idle',
        '_stop_goal', '_cancel_upstream', '_begin_return', '_cancel', '_stop',
    ):
        setattr(node, name, getattr(ReturnHomeNode, name).__get__(node))
    manual = SimpleNamespace(abort=lambda: None, is_cancel_requested=False)
    old = NavigateToPose.Goal()
    old.pose.pose.position.x = 9.0
    node._send(_Goal(dashboard=manual, result=Future()), old)
    assert node._begin_return('l1') is None
    assert len(sent) == 1
    assert speeds == [50.0]
    result = Future()
    sent[0][1].set_result(SimpleNamespace(
        accepted=True, cancel_goal_async=cancel, get_result_async=lambda: result,
    ))
    assert cancels == [True]
    if cancel_while_waiting:
        assert node._cancel(Trigger.Request(), Trigger.Response()).success
    assert len(sent) == 1
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=None))
    if not cancel_while_waiting:
        home, acceptance = sent[1]
        assert home.pose.pose.position.x == 1.0
        result = Future()
        acceptance.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: result))
        result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=None))
    assert speeds == [50.0, 100.0]
    assert [request.pose.pose.position.x for request, _ in sent] == (
        [9.0] if cancel_while_waiting else [9.0, 1.0]
    )


def test_action_proxy_cancels_old_goal_before_sending_home():
    """Exercise the supervisor and a fake Nav2 server through rclpy actions."""
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future as RosFuture
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from vehicle_robot_link.return_home_node import ReturnHomeNode

    rclpy.init(args=['--ros-args', '-p', 'nav2:=true'], domain_id=88)
    executor = SingleThreadedExecutor()
    test_node = Node('return_home_test')
    supervisor = ReturnHomeNode()
    # This test isolates action proxy ordering; readiness is covered by the
    # policy tests and the end-to-end admission tests below.
    supervisor._navigation_missing = lambda require_auto_locked: ()
    executor.add_node(test_node)
    executor.add_node(supervisor)
    seen = []

    async def execute(handle):
        done = RosFuture(executor=executor)
        seen.append((handle, done))
        await done
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    backend = ActionServer(
        test_node, NavigateToPose, '/robot/nav2/navigate_to_pose', execute,
        cancel_callback=lambda _: CancelResponse.ACCEPT,
    )
    navigate = ActionClient(test_node, NavigateToPose, '/navigate_to_pose')
    start = test_node.create_client(Trigger, '/robot/return_home/start')
    drive = String(data='{"version":3,"linked":true,"armed":true,"motion_enabled":true,'
                        '"auto_locked":true,"lease_age_ms":10,"stop_reason":"none",'
                        '"loss":0,"rtt_ms_p95":null,"state_age_s":0.05,"boot_id":1,'
                        '"control_source":"rviz","ps4_receiver_ready":true,'
                        '"ps4_connected":false,"ps4_active":false}')

    def inputs():
        supervisor._on_operator(Bool(data=True))
        supervisor._on_drive(drive)

    def spin_until(condition):
        deadline = time.monotonic() + 6.0
        while not condition() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert condition()

    try:
        supervisor._policy.set_home({'x': 1.0, 'y': 2.0, 'yaw': 0.0})
        inputs()
        test_node.create_timer(0.1, inputs)
        spin_until(lambda: navigate.server_is_ready() and supervisor._downstream.server_is_ready())
        goal = NavigateToPose.Goal()
        goal.pose.pose.position.x = 9.0
        acceptance = navigate.send_goal_async(goal)
        spin_until(lambda: acceptance.done() and len(seen) == 1 and start.service_is_ready())
        old_result = acceptance.result().get_result_async()
        returning = start.call_async(Trigger.Request())
        spin_until(lambda: returning.done() and seen[0][0].is_cancel_requested)
        assert returning.result().success and len(seen) == 1
        seen[0][1].set_result(None)
        spin_until(lambda: old_result.done() and len(seen) == 2)
        assert old_result.result().status == GoalStatus.STATUS_ABORTED
        assert seen[1][0].request.pose.pose.position.x == 1.0
        seen[1][1].set_result(None)
        spin_until(lambda: not supervisor._policy.returning)
        assert [handle.request.pose.pose.position.x for handle, _ in seen] == [9.0, 1.0]
    finally:
        executor.shutdown()
        navigate.destroy()
        backend.destroy()
        test_node.destroy_node()
        supervisor.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('missing, expected', [
    ((), 'accept'),
    (('fresh usable LiDAR scan',), 'reject'),
])
def test_dashboard_goal_admission_requires_full_readiness_and_auto_lock(missing, expected):
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from rclpy.action import GoalResponse
    from vehicle_robot_link.return_home_node import ReturnHomeNode

    seen = []
    node = SimpleNamespace(
        _policy=SimpleNamespace(armed=True, returning=False),
        _goal=None,
        _downstream=SimpleNamespace(server_is_ready=lambda: True),
        _navigation_missing=lambda require_auto_locked: (
            seen.append(require_auto_locked) or missing
        ),
        get_logger=lambda: SimpleNamespace(warning=lambda *_args, **_kwargs: None),
    )

    response = ReturnHomeNode._admit_goal(node, None)

    assert seen == [True]
    assert response == (GoalResponse.ACCEPT if expected == 'accept' else GoalResponse.REJECT)


def test_managed_return_home_holds_the_saved_home_across_goal_cancel():
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import GoalResponse
    from std_srvs.srv import Trigger
    from vehicle_robot_link.return_home_node import _Goal, ReturnHomeNode

    home = {'x': 1.0, 'y': -0.5, 'yaw': 0.7}
    policy = ReturnHomePolicy()
    policy.update(0.0, armed=True, present=True, pose=home)
    speed_limits = []
    internal_goals = []
    node = SimpleNamespace(
        _policy=policy,
        _managed_home=None,
        _goal=None,
        _downstream=SimpleNamespace(server_is_ready=lambda: True),
        _navigation_missing=lambda require_auto_locked: (),
        _velocity=SimpleNamespace(publish=lambda _: None),
        _publish=lambda: speed_limits.append(policy.speed_limit),
        _send_home_if_idle=lambda: internal_goals.append(True),
        get_logger=lambda: SimpleNamespace(warning=lambda *_args, **_kwargs: None),
    )
    node._send_home_if_idle = ReturnHomeNode._send_home_if_idle.__get__(node)
    node._stop_goal = ReturnHomeNode._stop_goal.__get__(node)
    for name in (
        '_begin_return', '_start_managed', '_managed_goal_matches', '_admit_goal',
        '_finish_goal',
    ):
        setattr(node, name, getattr(ReturnHomeNode, name).__get__(node))

    response = ReturnHomeNode._start_managed(
        node, Trigger.Request(), Trigger.Response(),
    )

    assert response.success
    assert node._managed_home == home
    assert policy.returning and policy.speed_limit == 50.0
    assert internal_goals == []

    request = NavigateToPose.Goal()
    request.pose.header.frame_id = 'map'
    request.pose.pose.position.x = home['x']
    request.pose.pose.position.y = home['y']
    request.pose.pose.orientation.z = math.sin(home['yaw'] / 2.0)
    request.pose.pose.orientation.w = math.cos(home['yaw'] / 2.0)
    assert node._admit_goal(request) == GoalResponse.ACCEPT
    request.pose.pose.position.x += 0.1
    assert node._admit_goal(request) == GoalResponse.REJECT

    canceled_goal = _Goal(
        dashboard=SimpleNamespace(
            is_cancel_requested=True, canceled=lambda: None,
            succeed=lambda: None, abort=lambda: None,
        ),
        result=Future(), cancel=True, managed_return_home=True,
    )
    node._goal = canceled_goal
    ReturnHomeNode._finish_goal(node, canceled_goal, GoalStatus.STATUS_CANCELED, None)

    assert policy.returning and node._managed_home == home
    assert policy.speed_limit == 50.0
    assert internal_goals == []

    succeeded_goal = _Goal(
        dashboard=SimpleNamespace(
            is_cancel_requested=False, canceled=lambda: None,
            succeed=lambda: None, abort=lambda: None,
        ),
        result=Future(), managed_return_home=True,
    )
    node._goal = succeeded_goal
    ReturnHomeNode._finish_goal(node, succeeded_goal, GoalStatus.STATUS_SUCCEEDED, None)

    assert not policy.returning and node._managed_home is None
    assert speed_limits == [50.0, 100.0]


def test_nav2_velocity_is_zeroed_and_goal_canceled_when_readiness_is_lost():
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from geometry_msgs.msg import Twist
    from vehicle_robot_link.return_home_node import _Goal, ReturnHomeNode

    output, canceled = [], []
    goal = _Goal(dashboard=object(), handle=object())
    node = SimpleNamespace(
        _policy=SimpleNamespace(armed=True, returning=False, speed_limit=100.0),
        _goal=goal,
        _velocity=SimpleNamespace(publish=output.append),
        _navigation_missing=lambda require_auto_locked: ('fresh usable LiDAR scan',),
        _cancel_upstream=lambda _: canceled.append(True),
    )
    node._stop_goal = ReturnHomeNode._stop_goal.__get__(node)
    node._on_velocity = ReturnHomeNode._on_velocity.__get__(node)

    command = Twist()
    command.linear.x = 0.2
    node._on_velocity(command)

    assert goal.cancel
    assert canceled == [True]
    assert len(output) == 2
    assert all(message.linear.x == 0.0 and message.angular.z == 0.0 for message in output)


@pytest.mark.parametrize('version, reason, accepted, canceled', [
    (1, 'none', False, True), (3, 'none', True, False),
    (3, 'ps4_takeover', True, True), (3, 'ps4_estop', True, True),
])
def test_drive_feedback_version_and_ps4_stop(version, reason, accepted, canceled):
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from vehicle_robot_link.return_home_node import ReturnHomeNode

    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=True, pose={'x': 0, 'y': 0, 'yaw': 0})
    assert policy.start('manual') is None
    stopped = []
    node = SimpleNamespace(
        _policy=policy, _drive={}, _drive_at=float('-inf'), _present_until=float('inf'),
        _goal=None, _downstream=None,
        _stop_goal=lambda: stopped.append(True), _publish=lambda: None,
    )
    node._evaluate = ReturnHomeNode._evaluate.__get__(node)
    import json
    ReturnHomeNode._on_drive(node, SimpleNamespace(data=json.dumps({
        'version': version, 'linked': True, 'armed': True, 'motion_enabled': True,
        'auto_locked': False,
        'lease_age_ms': 10, 'stop_reason': reason, 'loss': 0, 'rtt_ms_p95': None,
        'state_age_s': 0.05, 'boot_id': 1, 'control_source': 'rviz',
        'ps4_receiver_ready': True, 'ps4_connected': False, 'ps4_active': False,
    })))
    assert bool(node._drive) is accepted
    assert bool(stopped) is canceled
    assert policy.returning is not canceled
