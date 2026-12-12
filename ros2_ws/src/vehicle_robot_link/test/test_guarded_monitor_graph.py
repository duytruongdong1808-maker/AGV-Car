"""Evaluate the pinned native monitor against a loopback laser, including restarts."""

import os
from pathlib import Path
import subprocess
import time

import pytest


@pytest.mark.parametrize('delayed_tf', [False, True])
def test_native_monitor_never_releases_pre_stop_authority(monkeypatch, tmp_path, delayed_tf):
    rclpy = pytest.importorskip('rclpy')
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TransformStamped, Twist
    from rclpy.duration import Duration
    from tf2_ros import TransformBroadcaster
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import GoalResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from vehicle_operator_interfaces.msg import CollisionSample, GuardedVelocity
    from vehicle_robot_link.nav_supervisor import NavSupervisor

    # Colcon CI installs the whole workspace before running this test.
    binary = Path(get_package_prefix('vehicle_navigation')) / 'lib/vehicle_navigation'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(os.getpid() % 50 + 60))
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    rclpy.init(args=['--ros-args', '-p', 'nav2:=true'])
    driver = Node('guard_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    scan = driver.create_publisher(LaserScan, '/scan', 10)
    velocity = driver.create_publisher(GuardedVelocity, '/guard/in', 1)
    samples, output = [], []
    driver.create_subscription(CollisionSample, '/robot/navigation/collision_sample',
                               samples.append, 10)
    driver.create_subscription(Twist, '/guard/out', lambda msg: output.append(msg.linear.x), 10)
    transition = driver.create_client(ChangeState, '/collision_monitor/change_state')
    ranges = [2.0] * 7
    tf = TransformBroadcaster(driver)
    publish_tf = delayed_tf

    def odometry():
        if publish_tf:
            transform = TransformStamped()
            transform.header.frame_id = 'odom'
            transform.child_frame_id = 'base'
            transform.header.stamp = (driver.get_clock().now() - Duration(seconds=0.06)).to_msg()
            transform.transform.rotation.w = 1.0
            tf.sendTransform(transform)

    driver.create_timer(0.05, odometry)

    def laser():
        if ranges:
            msg = LaserScan(angle_min=-0.3, angle_max=0.3, angle_increment=0.1,
                            range_min=0.01, range_max=5.0, ranges=ranges)
            msg.header.frame_id = 'base'
            age = Duration(seconds=0.2 if delayed_tf else 0.0)
            msg.header.stamp = (driver.get_clock().now() - age).to_msg()
            scan.publish(msg)

    driver.create_timer(0.04, laser)
    monitor = supervisor = None

    def until(condition):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if condition():
                return
        pytest.fail('guard graph timed out')

    def start():
        nonlocal monitor
        monitor = subprocess.Popen([str(binary / 'guarded_collision_monitor'), '--ros-args',
                                    '--params-file', str(params)])
        until(transition.service_is_ready)
        for step in (1, 3):
            req = ChangeState.Request()
            req.transition.id = step
            reply = transition.call_async(req)
            until(reply.done)
            assert reply.result().success

    def restart_supervisor():
        nonlocal supervisor
        if supervisor:
            executor.remove_node(supervisor)
            supervisor.destroy_node()
        supervisor = NavSupervisor()
        supervisor._navigation_missing = lambda **_: ()  # isolate the collision prerequisite
        executor.add_node(supervisor)
        supervisor._present_until = time.monotonic() + 60

    def send(proof):
        command = GuardedVelocity(sample=proof)
        command.velocity.linear.x = 0.15
        velocity.publish(command)

    def assert_held(proof):
        output.clear()
        for _ in range(8):
            count = len(output)
            send(proof)
            until(lambda: len(output) > count)
        assert all(v == 0.0 for v in output)

    params = tmp_path / 'guard.yaml'
    params.write_text(f"""collision_monitor:
  ros__parameters:
    base_frame_id: base
    odom_frame_id: {'odom' if delayed_tf else 'base'}
    base_shift_correction: {str(delayed_tf).lower()}
    transform_tolerance: 0.2
    enable_stamped_cmd_vel: false
    cmd_vel_in_topic: /guard/in
    cmd_vel_out_topic: /guard/out
    stop_pub_timeout: 60.0
    source_timeout: {1.0 if delayed_tf else 0.25}
    polygons: [PolygonStop]
    PolygonStop:
      type: polygon
      action_type: stop
      points: "[[0.3,0.3],[0.3,-0.3],[-0.3,-0.3],[-0.3,0.3]]"
      min_points: 3
      visualize: false
    observation_sources: [scan]
    scan:
      type: scan
      topic: /scan
""")
    try:
        restart_supervisor()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.orientation.w = 1.0
        assert supervisor._admit_goal(goal) == GoalResponse.REJECT
        start()
        until(lambda: samples and samples[-1].clear and not supervisor._collision_blocked)
        assert supervisor._admit_goal(goal) == GoalResponse.ACCEPT
        until(lambda: velocity.get_subscription_count() == 1)
        old = samples[-1]
        send(old)
        until(lambda: any(v > 0.1 for v in output))
        if delayed_tf:
            output.clear()
            for _ in range(20):
                before = len(output)
                send(samples[-1])
                until(lambda: len(output) > before)
                assert output[-1] > 0.1
                assert samples[-1].stop_epoch == old.stop_epoch
                end = time.monotonic() + 0.04
                until(lambda: time.monotonic() >= end)
            publish_tf = False
            until(lambda: not samples[-1].clear)
            assert_held(old)
            publish_tf = True
            until(lambda: samples[-1].clear)
            proof = samples[-1]
            ranges.clear()
            until(lambda: not samples[-1].clear)
            assert_held(proof)
            ranges[:] = [2.0] * 7
            until(lambda: samples[-1].clear)
            proof = samples[-1]
            ranges[:] = [0.15] * 7
            until(lambda: not samples[-1].clear)
            assert_held(proof)
            return
        # A command stream gap must revoke the proof, even if the sender
        # resumes before the supervisor's next watchdog callback.
        proof_before_gap = samples[-1]
        output.clear()
        time.sleep(0.17)
        send(proof_before_gap)
        until(lambda: samples[-1].stop_epoch != proof_before_gap.stop_epoch)
        assert all(v == 0.0 for v in output)
        assert_held(proof_before_gap)
        old = samples[-1]
        output.clear()
        send(old)
        until(lambda: any(v > 0.1 for v in output))
        ranges[:] = [0.15] * 7
        until(lambda: not samples[-1].clear)
        restart_supervisor()
        until(lambda: supervisor._collision.sample is not None)
        assert supervisor._admit_goal(goal) == GoalResponse.REJECT
        ranges[:] = [2.0] * 7
        until(lambda: samples[-1].clear and samples[-1].stop_epoch != old.stop_epoch)
        assert_held(old)
        proof = samples[-1]
        ranges.clear()
        until(lambda: not samples[-1].clear)
        assert_held(proof)
        ranges[:] = [0.15] * 7
        monitor.terminate()
        monitor.wait(timeout=8)
        until(lambda: not transition.service_is_ready())
        start()
        until(lambda: samples[-1].instance != old.instance and not samples[-1].clear)
        ranges[:] = [2.0] * 7
        until(lambda: samples[-1].clear)
        assert_held(proof)
        output.clear()
        send(samples[-1])
        until(lambda: any(v > 0.1 for v in output))
    finally:
        if monitor and monitor.poll() is None:
            monitor.terminate()
            monitor.wait(timeout=8)
        if supervisor:
            supervisor.destroy_node()
        driver.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
