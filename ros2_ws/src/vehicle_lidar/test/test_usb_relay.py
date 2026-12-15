import ctypes as C
import os
import socket
import stat

import pytest

from vehicle_lidar.usb_bridge import CdcPort, USB_TIMEOUT, parse_args
from vehicle_lidar.usb_wire import (
    Channel, HOST_FLAG_OBSERVE_ONLY, Record, StreamDecoder, encode_record,
)
from vehicle_lidar.usb_relay import (
    IPC_DEVICE_RECORD,
    IPC_HOST_RECORD,
    IPC_OBSERVER_HEARTBEAT,
    DeviceRecordQueue,
    IpcDecoder,
    PrivateUnixListener,
    RecordAssembler,
    RelayDisconnected,
    RelayProtocolError,
    UsbRelay,
    channel_from_frame,
    encode_ipc,
)

RELAY_TEST_KEY = b"relay-test-secret-not-for-a-robot-2026"


def _host_record(sequence=1):
    return encode_record(
        Record(Channel.DRIVE, 1, sequence, b"test-record"),
        RELAY_TEST_KEY,
    )


def _drive_record(sequence, drive_kind):
    payload = bytearray(24)
    payload[:4] = b"ORCD"
    payload[4] = 4
    payload[5] = drive_kind
    return encode_record(
        Record(Channel.DRIVE, 1, sequence, bytes(payload),
               flags=HOST_FLAG_OBSERVE_ONLY),
        RELAY_TEST_KEY,
    )


class PartialTransferLib:
    def __init__(self, read_data=b"", read_count=None, write_count=None):
        self.read_data = read_data
        self.read_count = len(read_data) if read_count is None else read_count
        self.write_count = write_count
        self.written = bytearray()
        self.timeouts = []
        self.error_name = lambda _code: b"timeout"

    def libusb_bulk_transfer(self, _handle, _endpoint, buffer, size, transferred, timeout):
        self.timeouts.append(timeout)
        if self.write_count is None:
            count = min(size, self.read_count)
            C.memmove(buffer, self.read_data, count)
            transferred._obj.value = count
        else:
            count = min(size, self.write_count)
            self.written.extend(C.string_at(buffer, count))
            transferred._obj.value = count
        return USB_TIMEOUT


class FakePort:
    def __init__(self, *, max_write=2):
        self.max_write = max_write
        self.written = bytearray()
        self.closed = False
        self.reads = []

    def read_chunk(self, timeout_ms=100):
        self.reads.append(timeout_ms)
        return b""

    def write_chunk(self, data, timeout_ms=100):
        assert 0 <= timeout_ms <= 100
        count = min(self.max_write, len(data))
        self.written.extend(data[:count])
        return count

    def close(self):
        self.closed = True


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return int(self.now * 1_000_000_000)


def _cdc_port_with_library(lib):
    port = CdcPort.__new__(CdcPort)
    port.lib = type("Lib", (), {
        "libusb_bulk_transfer": staticmethod(lib.libusb_bulk_transfer),
        "libusb_error_name": staticmethod(lib.error_name),
    })()
    port.handle = C.c_void_p(1)
    port.bulk_in = 0x81
    port.bulk_out = 0x02
    return port


def test_timeout_preserves_transferred_bytes():
    read_library = PartialTransferLib(read_data=b"abc", read_count=3)
    read_port = _cdc_port_with_library(read_library)
    assert read_port.read_chunk(timeout_ms=7) == b"abc"
    assert read_port.read_chunk(timeout_ms=0) == b"abc"
    assert read_library.timeouts == [7, 1]

    write_library = PartialTransferLib(write_count=2)
    write_port = _cdc_port_with_library(write_library)
    assert write_port.write_chunk(b"abcdef", timeout_ms=7) == 2
    assert write_library.written == b"ab"


def test_short_write_never_restarts_frame():
    client, peer = socket.socketpair()
    clock = FakeClock()
    port = FakePort(max_write=2)
    relay = UsbRelay(client, port, monotonic=clock.monotonic,
                     monotonic_ns=clock.monotonic_ns)
    frame = _host_record()
    peer.sendall(encode_ipc(IPC_OBSERVER_HEARTBEAT) + encode_ipc(IPC_HOST_RECORD, frame))

    for _ in range(100):
        relay.step(read_timeout_ms=0)
        if not relay.host_queue and relay.current_usb_frame is None:
            break

    assert bytes(port.written) == frame
    assert len(port.written) == len(frame)
    assert len(port.reads) <= 100
    relay.close()
    peer.close()


def test_relay_accepts_authenticated_observe_only_header_flag():
    frame = _drive_record(1, 1)
    assert channel_from_frame(frame) is None  # Device-to-host records cannot carry it.
    assert channel_from_frame(frame, allow_observe_only=True) == int(Channel.DRIVE)


def test_stop_discards_queued_drive_motion_and_finishes_partial_frame():
    client, peer = socket.socketpair()
    clock = FakeClock()
    port = FakePort(max_write=2)
    relay = UsbRelay(client, port, monotonic=clock.monotonic,
                     monotonic_ns=clock.monotonic_ns)
    first = _drive_record(1, 3)  # CMD: already partially written.
    pending_cmd = _drive_record(2, 3)
    pending_arm = _drive_record(3, 4)
    pending_source = _drive_record(4, 9)
    stop = _drive_record(5, 5)
    try:
        peer.sendall(
            encode_ipc(IPC_OBSERVER_HEARTBEAT)
            + encode_ipc(IPC_HOST_RECORD, first)
        )
        relay.step(read_timeout_ms=0)
        assert relay.current_usb_frame == first
        assert relay.current_usb_offset == 2

        peer.sendall(
            encode_ipc(IPC_OBSERVER_HEARTBEAT)
            + encode_ipc(IPC_HOST_RECORD, pending_cmd)
            + encode_ipc(IPC_HOST_RECORD, pending_arm)
            + encode_ipc(IPC_HOST_RECORD, pending_source)
        )
        relay.step(read_timeout_ms=0)
        assert len(relay.host_queue) == 3

        peer.sendall(encode_ipc(IPC_HOST_RECORD, stop))
        relay.step(read_timeout_ms=0)
        assert relay.current_usb_frame == first
        assert relay.current_usb_offset > 2
        assert len(relay.host_queue) == 1
        assert relay.host_queue[0].frame == stop

        port.max_write = len(stop)
        for _ in range(10):
            relay.step(read_timeout_ms=0)
            if relay.current_usb_frame is None and not relay.host_queue:
                break
        decoded = StreamDecoder(RELAY_TEST_KEY).feed(bytes(port.written))
        assert [record.seq for record in decoded] == [1, 5]
        assert [record.payload[5] for record in decoded] == [3, 5]
    finally:
        relay.close()
        peer.close()


def test_delayed_partial_write_is_closed_instead_of_replayed():
    client, peer = socket.socketpair()
    clock = FakeClock()
    port = FakePort(max_write=0)
    relay = UsbRelay(client, port, monotonic=clock.monotonic,
                     monotonic_ns=clock.monotonic_ns)
    frame = _host_record(2)
    peer.sendall(encode_ipc(IPC_OBSERVER_HEARTBEAT) + encode_ipc(IPC_HOST_RECORD, frame))
    relay.step(read_timeout_ms=0)
    assert relay.current_usb_frame == frame
    assert port.written == b""

    clock.now = 0.101
    with pytest.raises(RelayDisconnected):
        relay.step(read_timeout_ms=0)
    assert port.written == b""
    assert port.closed
    peer.close()


def test_malformed_host_frame_closes_without_usb_write():
    client, peer = socket.socketpair()
    port = FakePort()
    relay = UsbRelay(client, port)
    peer.sendall(
        encode_ipc(IPC_OBSERVER_HEARTBEAT) +
        encode_ipc(IPC_HOST_RECORD, b"\x00")
    )
    with pytest.raises(RelayProtocolError):
        relay.step(read_timeout_ms=0)
    assert port.written == b""
    assert port.closed
    peer.close()


def test_one_owner_one_client(tmp_path):
    listener = PrivateUnixListener(tmp_path, "full-usb.sock")
    first = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    second = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    accepted = None
    try:
        first.connect(listener.path)
        accepted = listener.accept_one()
        assert accepted is not None
        second.connect(listener.path)
        assert listener.accept_one(active_client=accepted) is None
        assert listener.mode == 0o600
        with pytest.raises(OSError):
            second.sendall(b"not accepted")
    finally:
        first.close()
        second.close()
        if accepted is not None:
            accepted.close()
        listener.close()


def test_slow_client_and_disconnect():
    queue = DeviceRecordQueue(max_frames=2)
    assert queue.push(b"scan-1\x00", channel=3, timestamp_ns=1)
    assert queue.push(b"hardware-1\x00", channel=4, timestamp_ns=2)
    assert queue.push(b"drive-state\x00", channel=2, timestamp_ns=3)
    assert queue.dropped == 1
    assert len(queue) == 2
    assert [item.channel for item in queue.items] == [4, 2]

    client, peer = socket.socketpair()
    relay = UsbRelay(client, FakePort())
    peer.close()
    with pytest.raises(RelayDisconnected):
        relay.step(read_timeout_ms=0)
    relay.close()


def test_no_automatic_rearm_or_lidar_restart():
    args = parse_args(["serve-full"])
    assert args.command == "serve-full"
    assert not hasattr(args, "start")

    client, peer = socket.socketpair()
    clock = FakeClock()
    port = FakePort()
    relay = UsbRelay(client, port, observer_timeout_s=0.1,
                     monotonic=clock.monotonic,
                     monotonic_ns=clock.monotonic_ns)
    peer.sendall(encode_ipc(IPC_OBSERVER_HEARTBEAT))
    relay.step(read_timeout_ms=0)
    assert port.written == b""
    clock.now = 0.2
    with pytest.raises(RelayDisconnected):
        relay.step(read_timeout_ms=0)
    assert port.written == b""
    assert port.closed
    peer.close()


def test_ipc_decoder_keeps_split_timestamped_record():
    message = encode_ipc(IPC_DEVICE_RECORD, b"record\x00", timestamp_ns=1234)
    decoder = IpcDecoder()
    assert decoder.feed(message[:5]) == []
    decoded = decoder.feed(message[5:])
    assert len(decoded) == 1
    assert decoded[0].kind == IPC_DEVICE_RECORD
    assert decoded[0].timestamp_ns == 1234
    assert decoded[0].payload == b"record\x00"


def test_record_timestamp_uses_first_received_byte_and_bounds_frame():
    assembler = RecordAssembler()
    assert assembler.feed(b"part", 44) == []
    assert assembler.feed(b"ial\x00", 90) == [(b"partial\x00", 44)]
    with pytest.raises(RelayProtocolError):
        assembler.feed(b"x" * 567, 100)


def test_private_socket_rejects_symlink_and_reclaims_only_stale_socket(tmp_path):
    outside = tmp_path / "outside"
    outside.write_text("keep", encoding="utf-8")
    root = tmp_path / "agv"
    root.mkdir(mode=0o700)
    link_path = root / "linked.sock"
    link_path.symlink_to(outside)
    with pytest.raises(RelayProtocolError):
        PrivateUnixListener(tmp_path, "linked.sock")
    assert outside.read_text(encoding="utf-8") == "keep"

    stale_path = root / "stale.sock"
    stale = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    stale.bind(str(stale_path))
    stale.close()
    listener = PrivateUnixListener(tmp_path, "stale.sock")
    assert stat.S_ISSOCK(os.lstat(listener.path).st_mode)
    listener.close()


def test_live_socket_cannot_be_reclaimed_by_a_second_relay(tmp_path):
    first = PrivateUnixListener(tmp_path, "active.sock")
    try:
        assert stat.S_IMODE(os.lstat(first.root).st_mode) == 0o700
        with pytest.raises(RelayProtocolError):
            PrivateUnixListener(tmp_path, "active.sock")
    finally:
        first.close()


def test_ipc_rejects_oversized_or_unknown_messages():
    with pytest.raises(ValueError):
        encode_ipc(IPC_HOST_RECORD, b"x" * 567)
    malformed = b"NOPE" + b"\x01\x01\x00\x00" + b"\x00" * 8
    with pytest.raises(RelayProtocolError):
        IpcDecoder().feed(malformed)
