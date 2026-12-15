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
"""Exercise the supervisor's real ROS action and STOP path with no hardware."""

import json
import os
import time

import pytest


def test_real_ros_graph_cancels_late_backend_accept_after_collision(monkeypatch, tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav2_msgs.action')
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from vehicle_operator_interfaces.msg import CollisionSample, GuardedVelocity
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future
    from std_msgs.msg import Bool, String
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    rclpy.init(args=['--ros-args', '-p', 'nav2:=true'], domain_id=120 + os.getpid() % 60)
    supervisor = NavSupervisor()
    # Sensor/TF specifics are covered by test_navigation_readiness. This
    # graph test retains real ROS messages, action transport and stop gating.
    supervisor._navigation_missing = lambda **_: ()
    driver = Node('supervisor_test_fake_drive')
    backend = Node('supervisor_test_fake_nav2')
    front = SingleThreadedExecutor()
    upstream = SingleThreadedExecutor()
    front.add_node(supervisor)
    front.add_node(driver)
    upstream.add_node(backend)
    observed, cancels, executed = [], [], []
    finish_backend = Future()
    upstream_action = None
    client = None

    def cancel(handle):
        cancels.append(handle)
        return CancelResponse.ACCEPT

    async def execute(handle):
        executed.append(handle)
        await finish_backend
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()

    try:
        assert set(supervisor._lifecycle_clients) == {
            'slam_toolbox', 'controller_server', 'planner_server', 'velocity_smoother',
            'collision_monitor', 'bt_navigator',
        }
        assert not supervisor.get_publishers_info_by_topic('/cmd_vel_nav')
        upstream_action = ActionServer(
            backend, NavigateToPose, '/robot/nav2/navigate_to_pose',
            execute, cancel_callback=cancel,
        )
        client = ActionClient(driver, NavigateToPose, '/navigate_to_pose')
        monitor = driver.create_publisher(CollisionSample, '/robot/navigation/collision_sample', 1)
        sample = CollisionSample(instance='graph-fixture', clear=True)

        def publish_sample():
            sample.sequence += 1
            sample.steady_ns = time.monotonic_ns()
            monitor.publish(sample)
        driver.create_timer(0.05, publish_sample)
        drive = driver.create_publisher(String, '/robot/drive_state', 1)
        lease = driver.create_publisher(Bool, '/robot/operator_present', 1)
        velocity = driver.create_publisher(Twist, '/cmd_vel_smoothed', 1)
        driver.create_subscription(
            GuardedVelocity, '/robot/nav2/cmd_vel_limited',
            lambda msg: observed.append(msg.velocity.linear.x), 1,
        )
        feedback = String(data=json.dumps({
            'version': 3, 'linked': True, 'armed': True, 'motion_enabled': True,
            'auto_locked': True, 'lease_age_ms': 10, 'stop_reason': 'none', 'rtt_ms_p95': 20.0,
            'loss': 0.0, 'state_age_s': 0.05, 'boot_id': 4, 'control_source': 'rviz',
            'ps4_receiver_ready': True, 'ps4_connected': False, 'ps4_active': False,
        }))
        driver.create_timer(0.1, lambda: (drive.publish(feedback), lease.publish(Bool(data=True))))

        def spin_until(predicate, *, include_backend=False):
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                front.spin_once(timeout_sec=0.025)
                if include_backend:
                    upstream.spin_once(timeout_sec=0.0)
                if predicate():
                    return
            pytest.fail('ROS supervisor graph did not reach the expected state')

        spin_until(lambda: client.server_is_ready()
                   and supervisor._downstream.server_is_ready()
                   and not supervisor._collision_blocked
                   and supervisor._drive.get('armed') is True
                   and supervisor._present_until > time.monotonic())

        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'map'
        request.pose.pose.position.x = 0.8
        request.pose.pose.orientation.w = 1.0
        job = client.send_goal_async(request)
        spin_until(lambda: job.done() and supervisor._goal is not None)
        front_goal = job.result()
        assert front_goal.accepted and supervisor._goal.handle is None
        assert not executed

        # The backend executor has not yet handled its queued goal request.
        sample.stop_epoch += 1
        sample.clear = False
        publish_sample()
        spin_until(lambda: supervisor._goal.cancel)
        sample.clear = True
        publish_sample()
        spin_until(lambda: supervisor._current_authority() == (sample.instance, 1))

        trial = Twist()
        trial.linear.x = 0.25
        velocity.publish(trial)
        result = front_goal.get_result_async()
        spin_until(lambda: bool(executed and cancels and cancels[0].is_cancel_requested),
                   include_backend=True)
        prior_samples = len(observed)
        trial_timer = driver.create_timer(0.02, lambda: velocity.publish(trial))
        try:
            spin_until(lambda: len(observed) > prior_samples, include_backend=True)
        finally:
            driver.destroy_timer(trial_timer)
        finish_backend.set_result(None)
        spin_until(result.done, include_backend=True)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert observed and max(map(abs, observed)) == 0.0
        assert len(executed) == len(cancels) == 1
    finally:
        if not finish_backend.done():
            finish_backend.set_result(None)
        front.shutdown()
        upstream.shutdown()
        if client is not None:
            client.destroy()
        if upstream_action is not None:
            upstream_action.destroy()
        for node in (driver, backend, supervisor):
            node.destroy_node()
        rclpy.shutdown()
