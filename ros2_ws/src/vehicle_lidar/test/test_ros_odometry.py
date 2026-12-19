"""HTTP telemetry -> actual ROS Odometry and TF, without hardware actuation."""
import json
import math
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

rclpy = pytest.importorskip("rclpy")
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from test_odometry import telemetry


def test_live_odometry_polling_is_independent_of_ros_time(monkeypatch):
    from rclpy.clock import ClockType
    from vehicle_lidar import odom_node

    def inspect(node):
        timer, = node.timers
        assert timer.clock.clock_type == ClockType.STEADY_TIME
        assert node.get_clock().clock_type == ClockType.ROS_TIME

    monkeypatch.setattr(rclpy, "spin", inspect)
    odom_node.main(args=[])


def test_http_odometry_publishes_matching_tf_and_recovers_after_invalid_data(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(200 + os.getpid() % 30))
    payload = [telemetry()]
    payload[0]["odometry"]["valid"] = False

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            raw = json.dumps(payload[0]).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    process = subprocess.Popen([
        sys.executable, "-m", "vehicle_lidar.odom_node", "--ros-args", "-p",
        f"telemetry_url:=http://127.0.0.1:{server.server_port}/status",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    node = rclpy.create_node("orc_odometry_acceptance")
    messages, transforms = [], []
    node.create_subscription(Odometry, "/odom", messages.append, 10)
    node.create_subscription(TFMessage, "/tf", transforms.append, 10)

    def spin_until(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    try:
        assert spin_until(lambda: node.count_publishers("/odom") > 0)
        assert not spin_until(lambda: bool(messages), timeout=0.4)
        payload[0] = telemetry()
        assert spin_until(lambda: len(messages) >= 3 and bool(transforms))
        message = messages[-1]
        assert message.header.frame_id == "odom"
        assert message.child_frame_id == "base_footprint"
        assert message.pose.pose.position.x == pytest.approx(1.2)
        assert message.twist.twist.linear.y == pytest.approx(-0.1)
        assert message.pose.pose.orientation.z == pytest.approx(math.sqrt(0.5))
        assert spin_until(lambda: any(
            t.header.stamp == message.header.stamp
            for packet in transforms for t in packet.transforms
        ))
        matching = [t for packet in transforms for t in packet.transforms
                    if t.header.stamp == message.header.stamp]
        assert matching[0].child_frame_id == message.child_frame_id
        assert matching[0].transform.translation.x == message.pose.pose.position.x
        assert matching[0].transform.rotation == message.pose.pose.orientation

        payload[0] = telemetry()
        payload[0]["control"]["snapshot_stale"] = True
        spin_until(lambda: False, timeout=0.3)
        count = len(messages)
        assert not spin_until(lambda: len(messages) > count, timeout=0.4)
        payload[0] = telemetry()
        assert spin_until(lambda: len(messages) > count)
    finally:
        process.terminate()
        process.wait(timeout=8)
        server.shutdown()
        server.server_close()
        worker.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()


def check_hardware_status(monkeypatch, valid=True, enabled=True, publish_odometry=True):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(200 + os.getpid() % 30))
    payload = telemetry()
    payload["odometry"]["valid"] = valid
    requests = []
    release = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            requests.append(self.path)
            release.wait(timeout=8)
            raw = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    # Create subscriptions first and use the normal telemetry rate so the test
    # does not depend on DDS matching before one deliberately isolated sample.
    rclpy.init()
    node = rclpy.create_node("orc_hardware_acceptance")
    odometry, health = [], []
    node.create_subscription(Odometry, "/odom", odometry.append, 10)
    node.create_subscription(String, "/robot/hardware_status", health.append, 10)
    process = subprocess.Popen([
        sys.executable, "-m", "vehicle_lidar.odom_node", "--ros-args", "-p",
        f"telemetry_url:=http://127.0.0.1:{server.server_port}/status", "-p",
        "poll_hz:=10.0", "-p", "request_timeout_s:=8.0", "-p", "max_sample_age_s:=8.0", "-p",
        f"publish_hardware_status:={str(enabled).lower()}", "-p",
        f"publish_odometry:={str(publish_odometry).lower()}",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def spin_until(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    try:
        assert spin_until(lambda: bool(requests) and (
            not publish_odometry or node.count_publishers("/odom") > 0
        ) and (not enabled or node.count_publishers("/robot/hardware_status") > 0))
        release.set()
        assert spin_until(lambda: bool(health if enabled else odometry))
        spin_until(lambda: False, timeout=0.5)
        assert requests and all(path == "/status" for path in requests)
        assert bool(health) is enabled
        assert bool(odometry) is (valid and publish_odometry)
        if not publish_odometry:
            assert node.count_publishers("/odom") == 0
            assert node.count_publishers("/tf") == 0
        if enabled:
            message = json.loads(health[0].data)
            assert message["version"] == 1
            assert message["status"]["odometry"]["valid"] is valid
    finally:
        release.set()
        process.terminate()
        process.wait(timeout=8)
        server.shutdown()
        server.server_close()
        worker.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()


def test_health_published_with_odometry(monkeypatch):
    check_hardware_status(monkeypatch)


def test_health_published_when_odometry_invalid(monkeypatch):
    check_hardware_status(monkeypatch, valid=False)


def test_health_disabled_by_parameter(monkeypatch):
    check_hardware_status(monkeypatch, enabled=False)


def test_health_only_mode_does_not_advertise_odometry_or_tf(monkeypatch):
    """Keep hardware health available when the drive bridge owns odometry."""
    check_hardware_status(monkeypatch, publish_odometry=False)
