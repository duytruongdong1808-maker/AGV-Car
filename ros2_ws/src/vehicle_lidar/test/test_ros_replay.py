"""Real rclpy integration; no serial device is opened and no motor is driven."""
import json
import math
import os
import signal
import socket
import subprocess
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from vehicle_lidar.usb_bridge import prepare_replay_frame
from test_reference_host import make_scan


def test_real_laserscan_replay_and_tcp_reconnect(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(200 + os.getpid() % 30))
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(2)
    startup_timeout = 30
    server.settimeout(startup_timeout)
    port = server.getsockname()[1]
    connected, reconnected = threading.Event(), threading.Event()
    ready, stop = threading.Event(), threading.Event()
    errors = []

    def stream():
        try:
            sequence = 1
            for connection in range(2):
                client, _ = server.accept()
                if connection == 0:
                    connected.set()
                    server.settimeout(8)
                else:
                    reconnected.set()
                with client:
                    if not ready.wait(startup_timeout):
                        return
                    # Old frames must not appear as current scans.
                    stale = prepare_replay_frame(make_scan(), 4242, sequence, 1,
                                                 time.monotonic_ns() - 3_000_000_000)
                    client.sendall((json.dumps(stale) + "\n").encode())
                    for _ in range(30):
                        if stop.is_set():
                            return
                        frame = prepare_replay_frame(make_scan(valid_points=359, invalid_points=1),
                                                     4242, sequence, connection + 1)
                        payload = (json.dumps(frame) + "\n").encode()
                        client.sendall(payload + payload)  # Duplicate seq must be rejected.
                        sequence += 1
                        time.sleep(0.04)
        except Exception as error:
            if not stop.is_set():
                errors.append(error)

    worker = threading.Thread(target=stream, daemon=True)
    worker.start()
    process = subprocess.Popen([
        "ros2", "launch", "vehicle_lidar", "lidar.launch.py", "rviz:=false", f"port:={port}",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("lidar_replay_acceptance")
    messages = []
    subscription = node.create_subscription(LaserScan, "/scan", messages.append, qos_profile_sensor_data)
    try:
        # Finish cold launch and discovery before timing the replay itself.
        startup_deadline = time.monotonic() + startup_timeout
        while time.monotonic() < startup_deadline and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            if connected.is_set() and node.count_publishers("/scan"):
                ready.set()
                break
        assert ready.is_set(), "LiDAR launch did not connect and advertise /scan"

        deadline = time.monotonic() + 12
        while time.monotonic() < deadline and not errors:
            rclpy.spin_once(node, timeout_sec=0.05)
            if reconnected.is_set() and len(messages) >= 40:
                break
        assert not errors
        assert reconnected.is_set(), "LiDAR client did not reconnect"
        assert len(messages) >= 40, "Frames must continue after TCP reconnect"
        for message in messages:
            assert message.header.frame_id == "lidar_link"
            assert len(message.ranges) == len(message.intensities) == 360
            assert message.ranges[0] == pytest.approx(1.0)
            assert math.isnan(message.ranges[-1])
            assert message.angle_increment == pytest.approx(math.pi / 180)
            assert message.angle_max == pytest.approx(math.radians(359))
            assert message.scan_time == pytest.approx(0.2)
            assert message.time_increment == 0
    finally:
        stop.set()
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=10)
        server.close()
        worker.join(timeout=2)
