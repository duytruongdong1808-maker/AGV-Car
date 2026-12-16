"""ROS-free USB IPC, protocol, schema, and freshness regression tests."""

from collections import deque
import socket

import pytest

from vehicle_lidar.usb_relay import (
    IPC_DEVICE_RECORD,
    IPC_HEADER,
    IPC_HOST_RECORD,
    IPC_OBSERVER_HEARTBEAT,
    IpcDecoder,
    encode_ipc,
)
from vehicle_lidar.usb_wire import (
    BOOT_CAPS,
    HARDWARE,
    Channel,
    Record,
    derive_usb_key,
    encode_record,
    encode_lidar_request,
    fragment_scan,
    StreamDecoder,
)
from vehicle_robot_link.drive_link import (
    COMMAND,
    STATE,
    WELCOME,
    Kind,
    decode,
    encode,
)
from vehicle_robot_link.session import DriveSession
from vehicle_robot_link.usb_transport import BootCapabilities, UsbIpcTransport


SECRET = b"0123456789abcdef0123456789abcdef"
USB_KEY = derive_usb_key(SECRET)
EPOCH = 0x12345678
BOOT_ID = 0x11223344
ROBOT_NONCE = bytes(range(0x80, 0x90))


class FakeClock:
    def __init__(self, now_ns=10_000_000_000):
        self.now_ns = now_ns

    def monotonic(self):
        return self.now_ns / 1_000_000_000


def caps_frame(seq=1, *, epoch=EPOCH, boot=BOOT_ID, capabilities=0x3F, flags=0x03):
    payload = BOOT_CAPS.pack(
        0x4B32, 1, 0, boot, b"orc-test-build\x00\x00", capabilities, flags,
    )
    return encode_record(Record(Channel.BOOT_CAPS, epoch, seq, payload), USB_KEY)


def device_record(server, clock, channel, seq, payload, *, epoch=EPOCH):
    frame = encode_record(Record(channel, epoch, seq, payload), USB_KEY)
    server.sendall(encode_ipc(IPC_DEVICE_RECORD, frame, clock.now_ns))


def drain_host(server):
    server.setblocking(False)
    decoder = IpcDecoder()
    messages = []
    while True:
        try:
            data = server.recv(65536)
        except BlockingIOError:
            return messages
        if not data:
            return messages
        messages.extend(decoder.feed(data))


class ControlledWriteSocket:
    """Deterministic local socket for bounded short-write queue tests."""

    def __init__(self, *, send_limit=2):
        self.send_limit = send_limit
        self.blocked = False
        self.sent = bytearray()
        self.closed = False

    def setblocking(self, _blocking):
        pass

    def send(self, data):
        if self.blocked:
            raise BlockingIOError
        count = min(self.send_limit, len(data))
        self.sent.extend(data[:count])
        return count

    def close(self):
        self.closed = True


def _ready_usb_transport(connection):
    transport = UsbIpcTransport(
        SECRET, "unused", connection=connection,
    )
    transport._caps = BootCapabilities(
        BOOT_ID, "test-build", 0x3F, 0x03, EPOCH,
    )
    transport._state_proof = (b"stateTag", transport._clock_ns())
    return transport


def _host_command(kind, sequence):
    payload = COMMAND.pack(0.1, 0.0, 0.0, 0) if kind == Kind.CMD else (
        b"\x00" if kind == Kind.SET_SOURCE else b""
    )
    return encode(SECRET, kind, 0x55667788, sequence, payload)


def test_usb_session_v4_round_trip_over_one_authenticated_ipc_stream():
    """CAPS, HELLO/JOIN/WELCOME and STATE share one bounded USB transport."""
    host, relay = socket.socketpair()
    clock = FakeClock()
    transport = UsbIpcTransport(SECRET, "unused", monotonic_ns=lambda: clock.now_ns,
                                connection=host)
    session = DriveSession(SECRET, ("not-resolved-in-usb-mode", 8771), clock.monotonic,
                           transport=transport)
    relay_decoder = StreamDecoder(USB_KEY)
    try:
        relay.sendall(encode_ipc(IPC_DEVICE_RECORD, caps_frame(), clock.now_ns))
        assert session.tick() is None
        assert transport.ready
        hello_messages = drain_host(relay)
        assert any(message.kind == IPC_OBSERVER_HEARTBEAT for message in hello_messages)
        hello_frames = [message for message in hello_messages if message.kind == IPC_HOST_RECORD]
        assert len(hello_frames) == 1
        hello_record = relay_decoder.feed(hello_frames[0].payload)[0]
        hello = decode(SECRET, hello_record.payload)
        assert hello_record.channel == Channel.DRIVE
        assert hello_record.epoch == EPOCH
        assert (hello.kind, hello.seq, len(hello.payload)) == (Kind.HELLO, 1, 16)

        device_record(
            relay, clock, Channel.DRIVE, 2,
            encode(SECRET, Kind.CHALLENGE, 0, 1, hello.payload + ROBOT_NONCE),
        )
        assert session.tick() is None
        join_message = next(message for message in drain_host(relay)
                            if message.kind == IPC_HOST_RECORD)
        join_record = relay_decoder.feed(join_message.payload)[0]
        join = decode(SECRET, join_record.payload)
        assert join.kind == Kind.JOIN and join.payload == hello.payload + ROBOT_NONCE

        device_record(
            relay, clock, Channel.DRIVE, 3,
            encode(SECRET, Kind.WELCOME, 0x55667788, 1,
                   WELCOME.pack(hello.payload, BOOT_ID, 0.1, 0.3, 200, 1000)),
        )
        assert session.tick() is None
        assert session.status()["linked"] is False

        clock.now_ns += 50_000_000
        state_payload = STATE.pack(
            BOOT_ID, 100_000, 0, 3, 0, 12, 1.25, -0.5, 0.25,
            0.1, 0.0, -0.05, 0, 0,
        )
        device_record(
            relay, clock, Channel.DRIVE, 4,
            encode(SECRET, Kind.STATE, 0x55667788, 2, state_payload),
        )
        sample = session.tick()
        assert sample is not None
        assert sample.x == pytest.approx(1.25)
        assert sample.y == pytest.approx(-0.5)
        assert session.status()["linked"] is True

        clock.now_ns += 50_000_000
        drain_host(relay)
        session.set_command(0.1, 0.0, 0.0)
        session.tick()
        command_message = next(message for message in drain_host(relay)
                               if message.kind == IPC_HOST_RECORD)
        command_record = relay_decoder.feed(command_message.payload)[0]
        command = decode(SECRET, command_record.payload[:-8])
        assert command.kind == Kind.CMD
        assert COMMAND.unpack(command.payload)[:3] == pytest.approx((0.1, 0.0, 0.0))
    finally:
        session.close()
        relay.close()


def test_unsent_host_commands_coalesce_and_stop_clears_pending_authority():
    connection = ControlledWriteSocket()
    connection.blocked = True
    transport = _ready_usb_transport(connection)
    try:
        assert transport.send(_host_command(Kind.CMD, 1))
        assert transport.send(_host_command(Kind.CMD, 2))
        assert [item.drive_kind for item in transport._outbound] == [int(Kind.CMD)]

        assert transport.send(_host_command(Kind.ARM, 3))
        assert transport.send(_host_command(Kind.SET_SOURCE, 4))
        assert [item.drive_kind for item in transport._outbound] == [
            int(Kind.CMD), int(Kind.ARM), int(Kind.SET_SOURCE),
        ]

        assert transport.send(_host_command(Kind.STOP, 5))
        assert [item.drive_kind for item in transport._outbound] == [int(Kind.STOP)]
    finally:
        transport.close()


def test_stop_preserves_partially_written_ipc_frame_then_clears_queued_motion():
    connection = ControlledWriteSocket(send_limit=2)
    transport = _ready_usb_transport(connection)
    try:
        assert transport.send(_host_command(Kind.CMD, 1))
        assert transport._outbound[0].offset == 2

        connection.blocked = True
        assert transport.send(_host_command(Kind.ARM, 2))
        assert transport.send(_host_command(Kind.SET_SOURCE, 3))
        assert transport.send(_host_command(Kind.STOP, 4))
        assert [item.drive_kind for item in transport._outbound] == [
            int(Kind.CMD), int(Kind.STOP),
        ]
        assert transport._outbound[0].offset == 2

        connection.blocked = False
        connection.send_limit = 4096
        transport._flush()
        envelopes = IpcDecoder().feed(bytes(connection.sent))
        records = StreamDecoder(USB_KEY).feed(
            b"".join(message.payload for message in envelopes
                     if message.kind == IPC_HOST_RECORD)
        )
        packets = [decode(SECRET, records[0].payload[:-8]),
                   decode(SECRET, records[1].payload)]
        assert [packet.kind for packet in packets] == [Kind.CMD, Kind.STOP]
        assert [packet.seq for packet in packets] == [1, 4]
    finally:
        transport.close()


def test_usb_lidar_control_uses_the_single_authenticated_writer_and_stop_priority():
    connection = ControlledWriteSocket()
    connection.blocked = True
    transport = _ready_usb_transport(connection)
    try:
        assert transport.send_channel(
            Channel.LIDAR_REQUEST, encode_lidar_request(1, 7, "start"),
        )
        assert len(transport._outbound) == 1
        assert transport._outbound[0].record_channel == Channel.LIDAR_REQUEST
        assert transport._outbound[0].lidar_action_code == 1

        assert transport.send_channel(
            Channel.LIDAR_REQUEST, encode_lidar_request(2, 7, "stop"),
        )
        assert len(transport._outbound) == 1
        assert transport._outbound[0].lidar_action_code == 2

        connection.blocked = False
        connection.send_limit = 4096
        transport._flush()
        messages = IpcDecoder().feed(bytes(connection.sent))
        records = StreamDecoder(USB_KEY).feed(
            b"".join(message.payload for message in messages
                     if message.kind == IPC_HOST_RECORD)
        )
        assert len(records) == 1
        assert records[0].channel == Channel.LIDAR_REQUEST
        assert records[0].flags == 1  # transport-wide observe-only mode stays latched
        assert records[0].payload == encode_lidar_request(2, 7, "stop")
    finally:
        transport.close()


def test_transport_diagnostics_distinguish_sequence_gaps_from_reorders():
    """Export authenticated outer sequence gaps and rejected reorders."""
    host, relay = socket.socketpair()
    clock = FakeClock()
    transport = UsbIpcTransport(
        SECRET, "unused", monotonic_ns=lambda: clock.now_ns, connection=host,
    )
    transport._caps = BootCapabilities(
        BOOT_ID, "test-build", 0x3F, 0x03, EPOCH,
    )
    try:
        envelopes = []
        for sequence in (1, 3, 2):
            frame = encode_record(
                Record(Channel.HARDWARE, EPOCH, sequence, b"fixture"), USB_KEY,
            )
            envelopes.append(encode_ipc(
                IPC_DEVICE_RECORD, frame, timestamp_ns=clock.now_ns,
            ))
        relay.sendall(b"".join(envelopes))
        transport._poll_input(clock.now_ns)
        diagnostics = transport.diagnostics()

        assert diagnostics["outer_sequence_gaps"] == 1
        assert diagnostics["outer_sequence_reorders"] == 1
        assert diagnostics["rejected_records"] == 1
    finally:
        transport.close()
        relay.close()


def test_lidar_stop_preserves_a_partial_start_frame_before_appending_stop():
    connection = ControlledWriteSocket(send_limit=2)
    transport = _ready_usb_transport(connection)
    try:
        assert transport.send_channel(
            Channel.LIDAR_REQUEST, encode_lidar_request(1, 7, "start"),
        )
        assert transport._outbound[0].offset == 2
        connection.blocked = True
        assert transport.send_channel(
            Channel.LIDAR_REQUEST, encode_lidar_request(2, 7, "stop"),
        )
        assert len(transport._outbound) == 2
        assert [item.lidar_action_code for item in transport._outbound] == [1, 2]
        assert transport._outbound[0].offset == 2
    finally:
        transport.close()


def test_hardware_schema_rejects_short_unknown_and_nonfinite_payloads():
    payload = HARDWARE.pack(
        2, 2, 0x1FFF, 123456, 0, 7600, 0, 0,
        10, -10, 0, 0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 3,
    )
    from vehicle_lidar.usb_wire import decode_hardware_payload

    decoded = decode_hardware_payload(payload)
    assert decoded["battery_v"] == pytest.approx(7.6)
    assert decoded["motor_duty"] == pytest.approx([0.01, -0.01, 0.0, 0.0])
    for invalid in (payload[:-1], bytes([1]) + payload[1:],
                    payload[:12] + b"\xff" + payload[13:]):
        with pytest.raises(ValueError):
            decode_hardware_payload(invalid)
    for offset in (22, 26):
        nonfinite = bytearray(payload)
        nonfinite[offset:offset + 4] = b"\x00\x00\xc0\x7f"
        with pytest.raises(ValueError, match="non-finite"):
            decode_hardware_payload(bytes(nonfinite))


def test_usb_hardware_status_uses_control_loop_stop_reason_independently():
    from vehicle_lidar.odometry import usb_hardware_status_message
    from vehicle_lidar.usb_wire import decode_hardware_payload

    payload = HARDWARE.pack(
        2, 2, 0x1FFF, 123456, 0, 7600, 0, 0,
        0, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 3,
    )
    import json

    message = json.loads(usb_hardware_status_message(
        decode_hardware_payload(payload), 0.02, build_id="test-build",
    ))
    assert message["status"]["stop_reason"] == "command-source-disconnected"
    assert message["status"]["odometry"]["valid"] is True
    assert message["status"]["control"]["armed"] is False
    assert message["status"]["control"]["motion_enabled"] is False


def test_usb_scan_conversion_keeps_front_positive_x_and_left_positive_y():
    import struct

    from vehicle_lidar.scan_node import laser_scan_fields
    from vehicle_lidar.usb_wire import SCAN_METRICS, decode_scan_payload

    ranges = [0] * 360
    ranges[0] = 1000
    ranges[90] = 2000
    payload = (
        SCAN_METRICS.pack(1, 200_000, 2, 358, 0, 90, 0, 0, 0, 0)
        + struct.pack("<360H", *ranges)
        + struct.pack("<360H", *([4] * 360))
    )
    scan = decode_scan_payload(payload)
    scan.update({"boot_id": 1, "seq": 1, "start_us": 100, "end_us": 200100})
    fields = laser_scan_fields(
        scan,
        now_sec=10,
        now_nanosec=500_000_000,
        bridge_age_s=0.01,
        frame_id="lidar_link",
        mirror_scan=False,
        mirror_scan_left_right=False,
        range_min_m=0.0,
        range_max_m=16.383,
        latency_compensation_s=0.0,
    )
    assert fields["angle_min"] == 0.0
    assert fields["angle_increment"] == pytest.approx(3.141592653589793 / 180.0)
    assert fields["ranges"][0] == pytest.approx(1.0)  # +x is forward.
    assert fields["ranges"][90] == pytest.approx(2.0)  # +y is left.
    assert (fields["stamp_sec"], fields["stamp_nanosec"]) == (10, 290_000_000)


class PacketTransport:
    """Small deterministic packet adapter for drive-counter freshness tests."""

    ready = True
    connected = True

    def __init__(self):
        self.incoming = deque()
        self.outgoing = deque()

    def send(self, packet):
        self.outgoing.append(decode(SECRET, packet))
        return True

    def recv(self):
        return self.incoming.popleft() if self.incoming else None

    def inject(self, kind, session, seq, payload):
        self.incoming.append(encode(SECRET, kind, session, seq, payload))

    def close(self):
        self.connected = False


def test_wrap_drift_sleep_reboot_and_new_seq_with_old_sample_are_not_fresh():
    clock = FakeClock(1_000_000_000)
    transport = PacketTransport()
    session = DriveSession(SECRET, ("unused", 8771), clock.monotonic, transport=transport)

    assert session.tick() is None
    hello = transport.outgoing.popleft()
    transport.inject(Kind.CHALLENGE, 0, 1, hello.payload + ROBOT_NONCE)
    session.tick()
    join = transport.outgoing.popleft()
    assert join.kind == Kind.JOIN
    transport.inject(
        Kind.WELCOME, 42, 1,
        WELCOME.pack(hello.payload, BOOT_ID, 0.1, 0.3, 200, 1000),
    )
    session.tick()

    transport.inject(
        Kind.STATE, 42, 2,
        STATE.pack(BOOT_ID, 0xFFFFFFF0, 0, 2, 0, 0,
                   1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
    )
    assert session.tick() is not None
    capture_age = session.state_capture_age_s()

    clock.now_ns += 50_000_000
    transport.inject(
        Kind.STATE, 42, 3,
        STATE.pack(BOOT_ID, 0x00000020, 0, 2, 0, 0,
                   1.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
    )
    assert session.tick() is not None
    assert session.state_capture_age_s() < capture_age + 0.1

    clock.now_ns += 50_000_000
    transport.inject(
        Kind.STATE, 42, 4,
        STATE.pack(BOOT_ID, 0x00000020, 0, 2, 0, 0,
                   9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
    )
    assert session.tick() is None
    assert session._state.x == pytest.approx(9.0)  # Link is live, pose proof is not.
    assert session.state_capture_age_s() > capture_age

    for seq, invalid_x in ((5, float("nan")), (6, float("inf"))):
        clock.now_ns += 50_000_000
        transport.inject(
            Kind.STATE, 42, seq,
            STATE.pack(BOOT_ID, 0x00000020, 0, 2, 0, 0,
                       invalid_x, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
        )
        assert session.tick() is None
        assert session._state.x == pytest.approx(9.0)

    # A rebooted drive ID in an otherwise live session forces a fresh HELLO.
    transport.inject(
        Kind.STATE, 42, 7,
        STATE.pack(BOOT_ID + 1, 10, 0, 2, 0, 0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
    )
    session.tick()
    reboot_hello = transport.outgoing.popleft()
    assert reboot_hello.kind == Kind.HELLO and reboot_hello.payload != hello.payload
    transport.inject(Kind.CHALLENGE, 0, 1, reboot_hello.payload + ROBOT_NONCE)
    session.tick()
    assert transport.outgoing.popleft().kind == Kind.JOIN
    transport.inject(
        Kind.WELCOME, 43, 1,
        WELCOME.pack(reboot_hello.payload, BOOT_ID + 1, 0.1, 0.3, 200, 1000),
    )
    session.tick()
    transport.inject(
        Kind.STATE, 43, 2,
        STATE.pack(BOOT_ID + 1, 10, 0, 2, 0, 0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0),
    )
    assert session.tick() is not None

    # A long executor sleep expires this new nonce-bound session.
    clock.now_ns += 2_000_000_000
    session.tick()
    assert session.status()["linked"] is False
    assert transport.outgoing[-1].kind == Kind.HELLO



@pytest.mark.parametrize("action", ["start", "stop"])
def test_observe_lidar_record_crosses_the_real_relay(action):
    from types import SimpleNamespace
    from vehicle_lidar.usb_relay import UsbRelay

    host, relay = socket.socketpair()
    writes = []
    port = SimpleNamespace(
        read_chunk=lambda _timeout_ms: b"",
        write_chunk=lambda data, _timeout_ms: writes.append(data) or len(data),
        close=lambda: None,
    )
    bridge = UsbRelay(relay, port)
    clock = FakeClock()
    transport = UsbIpcTransport(
        SECRET, "unused", monotonic_ns=lambda: clock.now_ns,
        connection=host, observe_only=True,
    )
    try:
        relay.sendall(encode_ipc(IPC_DEVICE_RECORD, caps_frame(), clock.now_ns))
        transport.recv()
        assert transport.send_channel(Channel.LIDAR_REQUEST, encode_lidar_request(1, 7, action))
        bridge.step(read_timeout_ms=0)
        record, = StreamDecoder(USB_KEY).feed(b"".join(writes))
        assert record.channel == Channel.LIDAR_REQUEST
        assert record.payload == encode_lidar_request(1, 7, action)
    finally:
        transport.close()
        bridge.close()



def test_expired_state_proof_blocks_drive_but_not_stop():
    connection = ControlledWriteSocket(send_limit=4096)
    clock = FakeClock()
    transport = UsbIpcTransport(SECRET, "unused", connection=connection,
                                monotonic_ns=lambda: clock.now_ns, observe_only=False)
    transport._caps = BootCapabilities(BOOT_ID, "test-build", 0x3F, 0x03, EPOCH)
    transport._state_proof = (b"stateTag", clock.now_ns)
    clock.now_ns += 150_000_000
    assert not transport.send(_host_command(Kind.ARM, 1))
    assert not transport.send(_host_command(Kind.CMD, 2))
    assert transport.send(_host_command(Kind.STOP, 3))


def test_lidar_heartbeat_clock_anchor_is_bound_to_live_state_proof():
    host, relay = socket.socketpair()
    clock = FakeClock()
    transport = UsbIpcTransport(SECRET, "unused", connection=host,
                                monotonic_ns=lambda: clock.now_ns)
    try:
        relay.sendall(encode_ipc(IPC_DEVICE_RECORD, caps_frame(), clock.now_ns))
        transport.recv()
        transport._state_proof = (b"stateTag", clock.now_ns)
        transport.service_lidar_heartbeat()
        [ack_request] = [packet for packet in drain_host(relay) if packet.kind == IPC_HOST_RECORD]
        record, = StreamDecoder(USB_KEY).feed(ack_request.payload)
        assert record.channel == Channel.LIDAR_HEARTBEAT
        assert record.payload == b"stateTag"
        clock.now_ns += 30_000_000
        device_record(relay, clock, Channel.LIDAR_HEARTBEAT, 2,
                      b"old--tag" + (100_000).to_bytes(4, "little"))
        transport.recv()
        assert transport.capture_earliest_at(120_000, clock.monotonic()) is None
        device_record(relay, clock, Channel.LIDAR_HEARTBEAT, 3,
                      b"stateTag" + (100_000).to_bytes(4, "little"))
        transport.recv()
        assert transport.capture_earliest_at(120_000, clock.monotonic()) == pytest.approx(10.01998)
    finally:
        transport.close()
        relay.close()
