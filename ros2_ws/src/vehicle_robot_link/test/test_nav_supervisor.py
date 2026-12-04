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
def lane():
    """Use ROS message types and supervisor methods but no hardware or timers."""
    pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from vehicle_robot_link.nav_supervisor import _Goal, NavSupervisor

    sent, commands, cancels, terminal = [], [], [], []
    result = Future()

    def send(request, **_):
        sent.append((request, Future()))
        return sent[-1][1]

    node = SimpleNamespace(
        _goal=None, _present_until=time.monotonic() + 20.0,
        _drive={'armed': True, 'loss': 0., 'stop_reason': 'none'},
        _drive_at=time.monotonic(), _degraded_since=None, _link_fault=False,
        _downstream=SimpleNamespace(send_goal_async=send),
        _velocity=SimpleNamespace(publish=commands.append),
        _navigation_missing=lambda **_: (),
    )
    for name in (
        '_evaluate', '_admit_goal', '_send', '_on_accepted', '_on_result',
        '_finish_goal', '_stop_goal', '_cancel_upstream', '_on_velocity', '_stop', '_on_collision',
    ):
        setattr(node, name, getattr(NavSupervisor, name).__get__(node))
    client = SimpleNamespace(
        is_cancel_requested=False, abort=lambda: terminal.append('aborted'),
        succeed=lambda: terminal.append('succeeded'),
    )
    goal = _Goal(dashboard=client, result=Future())
    request = NavigateToPose.Goal()
    node._send(goal, request)
    assert len(sent) == 1
    handle = SimpleNamespace(
        accepted=True, cancel_goal_async=lambda: cancels.append(True),
        get_result_async=lambda: result,
    )
    velocity = Twist()
    velocity.linear.x = 0.25
    return SimpleNamespace(
        node=node, goal=goal, request=request, handle=handle, sent=sent, commands=commands,
        cancels=cancels, terminal=terminal, result=result, velocity=velocity,
    )


def test_operator_loss_never_dispatches_home(lane):
    """An armed, healthy drive link does not replace operator presence."""
    from rclpy.action import GoalResponse

    lane.sent[0][1].set_result(lane.handle)
    lane.node._on_velocity(lane.velocity)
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
    lane.node._on_velocity(lane.velocity)
    assert lane.commands[-1].linear.x == 0.0
    assert len(lane.sent) == 1


def test_fault_recovery_never_resends_goal(lane):
    """A monitor STOP latches cancellation even if DO_NOTHING arrives next."""
    from nav2_msgs.msg import CollisionMonitorState

    lane.sent[0][1].set_result(lane.handle)
    state = CollisionMonitorState()
    state.action_type = CollisionMonitorState.STOP
    lane.node._on_collision(state)
    state.action_type = CollisionMonitorState.DO_NOTHING
    lane.node._on_collision(state)
    lane.node._evaluate()
    lane.node._on_velocity(lane.velocity)
    assert lane.cancels == [True]
    assert len(lane.sent) == 1
    assert lane.commands[-1].linear.x == 0.0
