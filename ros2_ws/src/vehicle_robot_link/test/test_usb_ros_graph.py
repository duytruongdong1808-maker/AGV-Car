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
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from vehicle_lidar.usb_wire import (
    LIDAR_RESULT,
    LIDAR_STATUS,
    SCAN_METRICS,
    Channel,
    Record,
    fragment_scan,
)
from vehicle_robot_link.drive_bridge import DriveBridge
from vehicle_robot_link.drive_link import State
from vehicle_robot_link.usb_transport import ReceivedRecord
from vehicle_operator_interfaces.msg import CollisionSample, GoalEpoch, GuardedVelocity
from vehicle_operator_interfaces.srv import UsbLidarCommand


@pytest.fixture
def ros_context():
    if rclpy.ok():
        pytest.skip("ROS context is already active in this process")
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.shutdown()


def make_bridge(monkeypatch, transport="udp", single_goal=False):
    import vehicle_robot_link.drive_bridge as module

    monkeypatch.setattr(
        module,
        "read_secret",
        lambda _path: (_ for _ in ()).throw(FileNotFoundError("test has no drive key")),
    )
    if transport != "udp" or single_goal:
        declare = DriveBridge.declare_parameter

        def declare_override(self, name, value, *args, **kwargs):
            if name == "transport":
                value = transport
            elif name == "single_goal":
                value = single_goal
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


def test_bridge_never_forwards_goal_a_velocity_after_goal_b_epoch(
    ros_context, monkeypatch,
):
    bridge = make_bridge(monkeypatch, single_goal=True)
    authority_faults = []
    original_authority_fault = bridge._on_single_goal_fault

    def capture_authority_fault(reason):
        authority_faults.append(reason)
        original_authority_fault(reason)

    bridge._on_single_goal_fault = capture_authority_fault
    sent = []
    bridge._link.set_command = lambda *values: sent.append(values)
    bridge._link.disarm = lambda: None
    authority = Node('nav_supervisor')
    monitor = Node('collision_monitor')
    qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    epochs = authority.create_publisher(GoalEpoch, '/robot/nav2/goal_epoch', qos)
    commands = monitor.create_publisher(
        GuardedVelocity, '/robot/nav2/cmd_vel_navigation_verified', 10,
    )
    executor = SingleThreadedExecutor()
    for node in (bridge, authority, monitor):
        executor.add_node(node)

    def spin_until(predicate):
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        pytest.fail('goal epoch bridge graph did not reach the expected state')

    def send_epoch(goal_id, generation, active):
        epochs.publish(GoalEpoch(goal_id=goal_id, generation=generation, active=active))
        spin_until(lambda: (
            bridge._goal_epoch_tracker.current is not None
            and bridge._goal_epoch_tracker.current.goal_id == goal_id
            and bridge._goal_epoch_tracker.current.generation == generation
            and bridge._goal_epoch_tracker.current.active == active
        ))

    def send_command(goal_id, generation, sequence, x=0.2):
        sent.clear()
        command = GuardedVelocity(
            goal_id=goal_id,
            goal_generation=generation,
            sample=CollisionSample(
                instance='collision-monitor', sequence=sequence, stop_epoch=0,
                steady_ns=time.monotonic_ns(), clear=True,
            ),
        )
        command.velocity.linear.x = x
        commands.publish(command)
        spin_until(lambda: bool(sent))

    try:
        spin_until(lambda: epochs.get_subscription_count() == 1)
        send_epoch('', 0, False)
        send_epoch('goal-a', 1, True)
        spin_until(lambda: commands.get_subscription_count() == 1)
        send_command('goal-a', 1, 1, x=0.0)
        send_command('goal-a', 1, 2)
        assert sent[-1] == (0.2, 0.0, 0.0)

        send_epoch('goal-a', 2, False)
        send_epoch('goal-b', 3, True)
        sent.clear()
        send_command('goal-a', 1, 3)
        assert sent
        assert all(command == (0.0, 0.0, 0.0) for command in sent)
        assert bridge._single_goal_fault_latched is True
        assert authority_faults == [
            'post-collision goal generation or proof is stale',
        ]
    finally:
        executor.shutdown()
        for node in (bridge, authority, monitor):
            executor.remove_node(node)
            node.destroy_node()


def test_usb_lidar_service_requires_fresh_generation_and_uses_bridge_writer(
    ros_context, monkeypatch,
):
    from vehicle_lidar.usb_wire import Channel, LIDAR_REQUEST

    bridge = make_bridge(monkeypatch, transport='usb_only')
    sent = []
    published = []
    bridge._usb_transport = SimpleNamespace(
        connected=True,
        ready=True,
        send_channel=lambda channel, payload: sent.append((channel, payload)) or True,
    )
    bridge._link.status = lambda: {'linked': True}
    bridge._usb_lidar_status_pub = SimpleNamespace(publish=published.append)

    start = UsbLidarCommand.Request()
    start.request_id = 'rviz-lidar-1'
    start.action = 'start'
    start.generation = 7
    response = UsbLidarCommand.Response()
    bridge._usb_lidar_command(start, response)
    assert not response.accepted
    assert 'fresh' in response.reason

    bridge._usb_lidar_status = {
        'request_id': 0, 'generation': 7, 'owner': 'none', 'motor_state': 'stopped',
        'flags': 0x0B, 'target_millihz': 0, 'speed_millihz': 0,
        'sample_us': 123, 'reason_code': 0,
    }
    bridge._usb_lidar_status_received_ns = time.monotonic_ns()
    stale_generation = UsbLidarCommand.Request()
    stale_generation.request_id = 'rviz-lidar-stale'
    stale_generation.action = 'start'
    stale_generation.generation = 6
    stale_response = UsbLidarCommand.Response()
    bridge._usb_lidar_command(stale_generation, stale_response)
    assert not stale_response.accepted
    assert 'generation changed' in stale_response.reason

    bridge._usb_lidar_command(start, response)
    assert response.accepted
    assert sent == []  # service only stages; the bridge timer owns the USB writer
    bridge._dispatch_usb_lidar_request()
    assert len(sent) == 1
    assert sent[0][0] == Channel.LIDAR_REQUEST
    assert LIDAR_REQUEST.unpack(sent[0][1]) == (1, 7, 1, 5500)

    stop = UsbLidarCommand.Request()
    stop.request_id = 'rviz-lidar-stop-2'
    stop.action = 'stop'
    stop.generation = 0
    bridge._usb_lidar_status_received_ns = 0  # STOP remains available without fresh status.
    stopped = UsbLidarCommand.Response()
    bridge._usb_lidar_command(stop, stopped)
    assert stopped.accepted
    assert json.loads(published[-1].data)['phase'] == 'superseded'
    bridge._dispatch_usb_lidar_request()
    assert [LIDAR_REQUEST.unpack(payload)[2] for _, payload in sent] == [1, 2]
    assert sent[-1][0] == Channel.LIDAR_REQUEST
    bridge.destroy_node()


def test_usb_lidar_ack_and_fresh_status_are_correlated_to_operator_request(
    ros_context, monkeypatch,
):
    bridge = make_bridge(monkeypatch, transport='usb_only')
    messages = []
    bridge._usb_lidar_status_pub = SimpleNamespace(publish=messages.append)
    bridge._usb_lidar_last_request = {
        'request_id': 'rviz-lidar-start-9',
        'wire_request_id': 9,
        'action': 'start',
        'generation': 7,
    }
    received_ns = time.monotonic_ns()
    payloads = [
        (Channel.LIDAR_RESULT, LIDAR_RESULT.pack(9, 8, 3, 0, 0)),
        (Channel.LIDAR_STATUS, LIDAR_STATUS.pack(9, 8, 2, 2, 0x2F, 5500, 5500, 1234, 0)),
    ]
    events = deque(
        ReceivedRecord(Record(channel, 12, index + 1, payload), received_ns)
        for index, (channel, payload) in enumerate(payloads)
    )
    bridge._link.drain_transport_events = lambda: tuple(events.popleft() for _ in range(len(events)))
    bridge._dispatch_usb_records()
    decoded = [json.loads(message.data) for message in messages]
    assert [event['kind'] for event in decoded] == ['result', 'status']
    assert all(event['request_id'] == 'rviz-lidar-start-9' for event in decoded)
    assert decoded[0]['phase'] == 'acknowledged'
    assert decoded[1]['motor_state'] == 'running'
    assert bridge._usb_lidar_status['generation'] == 8
    bridge.destroy_node()


def test_usb_lidar_start_ack_timeout_sends_one_safety_stop(monkeypatch):
    import vehicle_robot_link.drive_bridge as module
    from vehicle_lidar.usb_wire import LIDAR_REQUEST

    sent = []
    events = []
    now = [50.0]
    bridge = SimpleNamespace(
        _usb_transport=SimpleNamespace(
            send_channel=lambda channel, payload: sent.append((channel, payload)) or True,
        ),
        _usb_lidar_lock=__import__('threading').Lock(),
        _usb_lidar_pending={
            'request_id': 'rviz-start-timeout', 'wire_request_id': 1,
            'action': 'start', 'generation': 7, 'created_at': 45.0,
            'sent_at': 47.0,
        },
        _usb_lidar_last_request={'request_id': 'rviz-start-timeout', 'wire_request_id': 1},
        _usb_lidar_next_request_id=1,
        _publish_usb_lidar_event=events.append,
        _send_usb_lidar_safety_stop=lambda generation: (
            module.DriveBridge._send_usb_lidar_safety_stop(bridge, generation)
        ),
    )
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(module.time, 'monotonic_ns', lambda: int(now[0] * 1e9))
    module.DriveBridge._dispatch_usb_lidar_request(bridge)
    assert events[0]['phase'] == 'timeout'
    assert len(sent) == 1
    assert LIDAR_REQUEST.unpack(sent[0][1]) == (2, 7, 2, 0)
    assert bridge._usb_lidar_pending is None



def test_usb_arm_and_periodic_send_are_gated_by_supervisor_proof(ros_context, monkeypatch):
    from std_srvs.srv import Trigger
    from test_usb_faults import drive_sample
    from vehicle_robot_link.usb_guard import UsbGuardState

    bridge = make_bridge(monkeypatch, transport='usb_only')
    bridge._usb_guard.observe_only = False
    events = []
    mode = {'stopping': False}
    bridge._link._transport = SimpleNamespace(connected=True, ready=True)
    bridge._link.status = lambda: drive_sample()
    bridge._link.arm = lambda: events.append('arm') or True
    def disarm():
        mode['stopping'] = True
        events.append('stop')
        return True
    def tick():
        events.append('safe tick' if mode['stopping'] else 'unchecked tick')
    bridge._link.disarm = disarm
    bridge._link.tick = tick

    try:
        assert not bridge._arm(Trigger.Request(), Trigger.Response()).success
        assert events == []
        bridge._usb_motion_readiness = dict(
            version=1, checked_at=time.monotonic(), preparation_ready=True, start_blocker='',
        )
        assert bridge._arm(Trigger.Request(), Trigger.Response()).success
        assert bridge._usb_guard.state == UsbGuardState.ARM_PENDING
        bridge._usb_motion_readiness['checked_at'] = time.monotonic() - 0.26
        bridge._tick()
        assert events == ['arm', 'stop', 'safe tick']
        assert bridge._usb_guard.state == UsbGuardState.FAULT_LATCHED
    finally:
        bridge._link._transport = None
        bridge.destroy_node()
