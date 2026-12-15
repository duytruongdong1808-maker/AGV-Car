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
"""Verify goal handoff through the real Jazzy smoother on an isolated ROS graph."""

import json
import os
from pathlib import Path
import subprocess
import time

import pytest


def test_goal_handoff_waits_for_native_smoother_zero(monkeypatch, tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future
    from std_msgs.msg import Bool, String
    from vehicle_operator_interfaces.msg import CollisionSample, GuardedVelocity
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    binary = (Path(get_package_prefix('vehicle_navigation')) /
              'lib/vehicle_navigation/guarded_velocity_smoother')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(60 + os.getpid() % 50))
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    params = tmp_path / 'smoother.yaml'
    params.write_text("""velocity_smoother:
  ros__parameters:
    enable_stamped_cmd_vel: false
    smoothing_frequency: 20.0
    feedback: OPEN_LOOP
    max_velocity: [0.35, 0.35, 1.2]
    min_velocity: [-0.35, -0.35, -1.2]
    max_accel: [0.5, 0.5, 1.5]
    max_decel: [-0.5, -0.5, -1.5]
    velocity_timeout: 1.0
""")
    process = subprocess.Popen([
        str(binary), '--ros-args', '--params-file', str(params),
        '-r', 'velocity_smoother:cmd_vel:=/robot/nav2/controller_verified',
        '-r', 'cmd_vel:=/cmd_vel_nav',
    ])
    rclpy.init(args=['--ros-args', '-p', 'nav2:=true'])
    supervisor = NavSupervisor()
    supervisor._navigation_missing = lambda **_: ()  # Isolate command handoff.
    probe = Node('smoother_test_probe')
    controller = Node('controller_server')
    duplicate = None
    executor = SingleThreadedExecutor()
    executor.add_node(supervisor)
    executor.add_node(probe)
    executor.add_node(controller)
    executions = []
    outputs = []
    filtered = []

    async def execute(handle):
        done = Future()
        executions.append(done)
        await done
        if handle.is_cancel_requested:
            handle.canceled()
        elif handle.request.pose.pose.position.x == 0.3:
            handle.abort()
            return NavigateToPose.Result(error_code=208)
        else:
            handle.succeed()
        return NavigateToPose.Result()

    backend = ActionServer(
        probe, NavigateToPose, '/robot/nav2/navigate_to_pose',
        execute, cancel_callback=lambda _: CancelResponse.ACCEPT,
    )
    client = ActionClient(probe, NavigateToPose, '/navigate_to_pose')
    transition = probe.create_client(ChangeState, '/velocity_smoother/change_state')
    monitor = probe.create_publisher(CollisionSample, '/robot/navigation/collision_sample', 1)
    drive = probe.create_publisher(String, '/robot/drive_state', 1)
    lease = probe.create_publisher(Bool, '/robot/operator_present', 1)
    controller_output = controller.create_publisher(Twist, '/cmd_vel_nav', 1)
    controller_seen = []
    probe.create_subscription(Twist, '/cmd_vel_nav', controller_seen.append, 10)
    stray_output = probe.create_publisher(Twist, '/cmd_vel_nav', 1)
    stray_smoother = probe.create_publisher(
        GuardedVelocity, '/robot/nav2/controller_verified', 1,
    )
    probe.create_subscription(Twist, '/cmd_vel_smoothed',
                              lambda msg: filtered.append(msg.linear.x), 10)
    probe.create_subscription(GuardedVelocity, '/robot/nav2/cmd_vel_limited',
                              lambda msg: outputs.append(msg.velocity.linear.x), 10)
    feedback = String(data=json.dumps({
        'version': 3, 'linked': True, 'armed': True, 'motion_enabled': True,
        'auto_locked': True, 'lease_age_ms': 10, 'stop_reason': 'none', 'rtt_ms_p95': 20.0,
        'loss': 0.0, 'state_age_s': 0.05, 'boot_id': 4, 'control_source': 'rviz',
        'ps4_receiver_ready': True, 'ps4_connected': False, 'ps4_active': False,
    }))
    sample = CollisionSample(instance='smoother-test', clear=True)

    def tick():
        sample.sequence += 1
        sample.steady_ns = time.monotonic_ns()
        monitor.publish(sample)
        drive.publish(feedback)
        lease.publish(Bool(data=True))

    probe.create_timer(0.04, tick)

    def until(condition):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if condition():
                return
        goal = supervisor._goal
        state = None if goal is None else (
            goal.controller_output_started, goal.controller_start_timestamp_ns,
            goal.controller_last_source_ns, goal.smoother_zero_barrier_seen,
        )
        pytest.fail(
            'native smoother graph timed out: '
            f'goal={state}, controller_seen={len(controller_seen)}, '
            f'controller_writer={supervisor._controller_writer_identity()}, '
            f'smoother_writer={supervisor._smoother_writer_identity()}'
        )

    def send_goal(x):
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'map'
        request.pose.pose.position.x = x
        request.pose.pose.orientation.w = 1.0
        response = client.send_goal_async(request)
        until(response.done)
        return response.result()

    try:
        until(transition.service_is_ready)
        for step in (1, 3):
            req = ChangeState.Request()
            req.transition.id = step
            response = transition.call_async(req)
            until(response.done)
            assert response.result().success
        until(lambda: client.server_is_ready() and supervisor._downstream.server_is_ready()
              and not supervisor._collision_blocked and supervisor._drive.get('armed') is True
              and supervisor._present_until > time.monotonic()
              and controller_output.get_subscription_count() >= 1)
        assert stray_smoother.get_subscription_count() == 1
        # The planner can abort before any controller has published a Twist.
        no_path = send_goal(0.3)
        assert no_path.accepted
        until(lambda: len(executions) == 1 and supervisor._goal.handle is not None)
        result = no_path.get_result_async()
        executions[0].set_result(None)
        until(result.done)
        assert result.result().result.error_code == 208
        until(lambda: not supervisor._handoff_pending)
        assert not supervisor._fence.path.exists()
        assert all(v == 0.0 for v in outputs)
        executions.clear()

        first = send_goal(0.8)
        assert first.accepted
        until(lambda: executions and supervisor._goal.handle is not None)
        goal_a_id = supervisor._goal_epoch_id
        goal_a_generation = supervisor._goal_epoch_generation
        previous = Twist()
        previous.linear.x = 0.18
        until(lambda: controller_output.get_subscription_count() > 0)
        controller_output.publish(previous)
        until(lambda: supervisor._goal.controller_output_started)
        def stream(velocity):
            controller_output.publish(velocity)

        stream_timer = probe.create_timer(0.04, lambda: stream(previous))
        until(lambda: any(v > 0.12 for v in outputs))
        # A different writer on the same topic must not steer the smoother.
        stray = Twist()
        stray.linear.x = -0.3
        filtered.clear()
        def send_stray():
            stray_output.publish(stray)
            stray_smoother.publish(GuardedVelocity(
                goal_id=supervisor._goal_epoch_id,
                goal_generation=supervisor._goal_epoch_generation,
                velocity=stray,
            ))

        stray_timer = probe.create_timer(0.02, send_stray)
        start = time.monotonic()
        until(lambda: time.monotonic() - start > 0.3)
        probe.destroy_timer(stray_timer)
        assert filtered and all(v >= 0.0 for v in filtered)
        probe.destroy_timer(stream_timer)

        before_stop_ns = time.time_ns()
        sample.stop_epoch += 1
        sample.clear = False
        tick()
        until(lambda: supervisor._goal.cancel)
        result = first.get_result_async()
        executions[0].set_result(None)
        until(result.done)
        sample.clear = True
        tick()
        until(lambda: not supervisor._collision_blocked)

        # The old backend is terminal, but the real smoother is still moving its
        # output toward zero (or holding the last command until timeout).
        assert filtered[-1] > 0.0
        assert not send_goal(-0.8).accepted
        # Even a zero from the same graph cannot satisfy the handoff if DDS
        # published it before the previous goal became terminal.
        supervisor._on_velocity(Twist(), {'source_timestamp': before_stop_ns})
        assert not send_goal(-0.8).accepted
        later = len(outputs)
        until(lambda: filtered and filtered[-1] == 0.0)
        until(lambda: not supervisor._handoff_pending)
        assert all(v == 0.0 for v in outputs[later:])

        second = send_goal(-0.8)
        assert second.accepted
        until(lambda: len(executions) == 2 and supervisor._goal.handle is not None)
        delayed_a = GuardedVelocity(
            goal_id=goal_a_id, goal_generation=goal_a_generation,
        )
        delayed_a.velocity.linear.x = 0.25
        filtered.clear()
        # Same supervisor writer and a current DDS timestamp still cannot
        # relabel an old goal's command as goal B.
        supervisor._smoother_verified.publish(delayed_a)
        stale_started = time.monotonic()
        until(lambda: time.monotonic() - stale_started > 0.3)
        assert filtered and all(value == 0.0 for value in filtered)
        new = Twist()
        new.linear.x = -0.18
        outputs.clear()
        # Smoother output alone must not move the next goal.
        supervisor._on_velocity(new)
        assert all(v == 0.0 for v in outputs)
        stream_timer = probe.create_timer(0.04, lambda: stream(new))
        until(lambda: any(v < -0.05 for v in outputs))
        probe.destroy_timer(stream_timer)
        assert all(v <= 0.0 for v in outputs)
        # The smoother keeps publishing after its input stops. This must not
        # conceal the controller timeout or let a late controller revive it.
        until(lambda: supervisor._goal.cancel)
        outputs.clear()
        stream_timer = probe.create_timer(0.04, lambda: stream(new))
        started = time.monotonic()
        until(lambda: time.monotonic() - started > 0.3)
        probe.destroy_timer(stream_timer)
        assert supervisor._goal.cancel
        assert outputs and all(v == 0.0 for v in outputs)
        result = second.get_result_async()
        executions[1].set_result(None)
        until(result.done)
        until(lambda: not supervisor._handoff_pending)

        third = send_goal(0.8)
        assert third.accepted
        until(lambda: len(executions) == 3 and supervisor._goal.handle is not None)
        stream_timer = probe.create_timer(0.04, lambda: stream(previous))
        outputs.clear()
        until(lambda: any(v > 0.05 for v in outputs))
        duplicate = Node('nav_supervisor')
        executor.add_node(duplicate)
        duplicate_publisher = duplicate.create_publisher(
            GuardedVelocity, '/robot/nav2/controller_verified', 1,
        )
        until(lambda: sum(p.node_name == 'nav_supervisor' for p in
                          supervisor.get_publishers_info_by_topic('/robot/nav2/controller_verified')) == 2)
        until(lambda: supervisor._goal.cancel)
        outputs.clear()
        started = time.monotonic()
        until(lambda: time.monotonic() - started > 0.3)
        assert outputs and all(v == 0.0 for v in outputs)
        probe.destroy_timer(stream_timer)
    finally:
        for execution in executions:
            if not execution.done():
                execution.set_result(None)
        process.terminate()
        process.wait(timeout=8)
        executor.shutdown()
        client.destroy()
        backend.destroy()
        if duplicate:
            duplicate.destroy_node()
        probe.destroy_node()
        supervisor.destroy_node()
        rclpy.shutdown()
