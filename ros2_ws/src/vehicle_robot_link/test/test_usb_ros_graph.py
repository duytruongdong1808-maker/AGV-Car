"""ROS graph checks for one STATE publisher and independent scan dispatch."""

from collections import deque
import json
import struct
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from vehicle_lidar.usb_wire import (
    SCAN_METRICS,
    Channel,
    Record,
    fragment_scan,
)
from vehicle_robot_link.drive_bridge import DriveBridge
from vehicle_robot_link.drive_link import State
from vehicle_robot_link.usb_transport import ReceivedRecord


@pytest.fixture
def ros_context():
    if rclpy.ok():
        pytest.skip("ROS context is already active in this process")
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.shutdown()


def make_bridge(monkeypatch, transport="udp"):
    import vehicle_robot_link.drive_bridge as module

    monkeypatch.setattr(
        module,
        "read_secret",
        lambda _path: (_ for _ in ()).throw(FileNotFoundError("test has no drive key")),
    )
    if transport != "udp":
        declare = DriveBridge.declare_parameter

        def declare_override(self, name, value, *args, **kwargs):
            if name == "transport":
                value = transport
            return declare(self, name, value, *args, **kwargs)

        monkeypatch.setattr(DriveBridge, "declare_parameter", declare_override)
    return DriveBridge()


def test_usb_bridge_defaults_to_observe_only_and_closes_unproved_velocity(ros_context, monkeypatch):
    from geometry_msgs.msg import Twist

    bridge = make_bridge(monkeypatch, "usb_only")
    sent = []
    bridge._link.set_command = lambda *values: sent.append(values)
    command = Twist()
    command.linear.x = 0.2

    assert bridge._observe_only is True
    assert bridge._usb_guard.observe_only is True
    bridge._on_command(command)
    assert sent == [(0.0, 0.0, 0.0)]
    bridge.destroy_node()


def spin_for(executor, seconds=0.35):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)


def test_one_sample_one_tf_uses_the_same_stamp(ros_context, monkeypatch):
    bridge = make_bridge(monkeypatch)
    probe = Node("usb_graph_one_sample_probe")
    odometry = []
    transforms = []
    probe.create_subscription(Odometry, "/odom", odometry.append, 10)
    probe.create_subscription(TFMessage, "/tf", transforms.append, 100)
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(probe)
    try:
        bridge._link.state_capture_age_s = lambda: 0.01
        bridge._link.state_latency_s = lambda: 0.0
        sample = State(
            77, 123456, 0, 2, 0, 0,
            1.0, -0.5, 0.25, 0.1, 0.0, -0.05, 0, 0,
        )
        bridge._publish_odometry(sample)
        spin_for(executor)
        bridge._publish_odometry(sample)
        spin_for(executor)
        assert len(odometry) == 1
        dynamic = [
            transform
            for message in transforms
            for transform in message.transforms
            if transform.header.frame_id == "odom"
            and transform.child_frame_id == "base_footprint"
        ]
        assert len(dynamic) == 1
        assert dynamic[0].header.stamp == odometry[0].header.stamp
    finally:
        executor.remove_node(bridge)
        executor.remove_node(probe)
        bridge.destroy_node()
        probe.destroy_node()


def test_no_scan_odom_coupling(ros_context, monkeypatch):
    bridge = make_bridge(monkeypatch, transport="usb_only")
    probe = Node("usb_graph_scan_independent_probe")
    odometry = []
    transforms = []
    scans = []
    probe.create_subscription(Odometry, "/odom", odometry.append, 10)
    probe.create_subscription(TFMessage, "/tf", transforms.append, 100)
    probe.create_subscription(LaserScan, "/scan_raw", scans.append, qos_profile_sensor_data)
    bridge._usb_scan_reassembler = __import__(
        "vehicle_lidar.usb_wire", fromlist=["ScanReassembler"],
    ).ScanReassembler()
    bridge._usb_frame_id = "lidar_link"
    bridge._usb_mirror_scan = False
    bridge._usb_mirror_scan_left_right = False
    bridge._usb_range_min = 0.0
    bridge._usb_range_max = 16.383
    bridge._usb_latency = 0.0
    bridge._usb_max_scan_age = 1.0
    count = 360
    serialized = (
        SCAN_METRICS.pack(1, 200_000, count, 0, 0, 90, 0, 0, 0, 0)
        + struct.pack("<360H", *([1000] * count))
        + struct.pack("<360H", *([7] * count))
    )
    fragments = fragment_scan(501, 1, 1000, 201000, serialized)
    received_ns = time.monotonic_ns()
    events = deque(
        ReceivedRecord(Record(Channel.SCAN, 9, index + 1, payload), received_ns)
        for index, payload in enumerate(fragments)
    )
    bridge._link.drain_transport_events = lambda: tuple(events.popleft() for _ in range(len(events)))
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(probe)
    try:
        spin_for(executor, 0.15)
        bridge._dispatch_link_outputs(None)
        spin_for(executor)
        assert len(scans) == 1
        assert scans[0].header.frame_id == "lidar_link"
        assert scans[0].ranges[0] == pytest.approx(1.0)
        assert odometry == []
        assert not [
            transform
            for message in transforms
            for transform in message.transforms
            if transform.header.frame_id == "odom"
            and transform.child_frame_id == "base_footprint"
        ]
    finally:
        executor.remove_node(bridge)
        executor.remove_node(probe)
        bridge.destroy_node()
        probe.destroy_node()


def test_usb_diagnostics_age_continues_after_sensor_stream_stops(ros_context, monkeypatch):
    import vehicle_robot_link.drive_bridge as module

    bridge = make_bridge(monkeypatch, transport="usb_only")
    messages = []
    bridge._usb_diagnostics = SimpleNamespace(publish=messages.append)
    bridge._usb_scan_last_received_ns = 1_000_000_000
    bridge._usb_hardware_last_received_ns = 2_000_000_000
    now_ns = [3_500_000_000]
    monkeypatch.setattr(module.time, "monotonic_ns", lambda: now_ns[0])
    try:
        bridge._publish_usb_diagnostics()
        status = json.loads(messages[-1].data)
        assert status["scan_age_s"] == pytest.approx(2.5)
        assert status["hardware_age_s"] == pytest.approx(1.5)

        now_ns[0] += 500_000_000
        bridge._publish_usb_diagnostics()
        status = json.loads(messages[-1].data)
        assert status["scan_age_s"] == pytest.approx(3.0)
        assert status["hardware_age_s"] == pytest.approx(2.0)
    finally:
        bridge.destroy_node()
