"""Bounded private IPC and one-owner raw USB CDC relay for Full USB mode."""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import errno
import math
import os
from pathlib import Path
import secrets
import socket
import stat
import struct
import tempfile
import time

from .usb_wire import (
    HEADER,
    HEADER_SIZE,
    HOST_FLAG_OBSERVE_ONLY,
    MAGIC,
    MAX_ENCODED_FRAME,
    MAX_PAYLOAD,
    MAX_RAW_RECORD,
    TAG_SIZE,
    VERSION,
    _cobs_decode,
)


IPC_MAGIC = b"AGVI"
IPC_VERSION = 1
IPC_HEADER = struct.Struct("<4sBBHQ")
IPC_DEVICE_RECORD = 1
IPC_HOST_RECORD = 2
IPC_OBSERVER_HEARTBEAT = 3
MAX_IPC_PAYLOAD = MAX_ENCODED_FRAME
DEVICE_QUEUE_FRAMES = 16
HOST_QUEUE_FRAMES = 4
DEFAULT_OBSERVER_TIMEOUT_S = 1.0
DEFAULT_WRITE_DEADLINE_S = 0.1
LOSSY_CHANNELS = {3, 4}  # SCAN and latest-value HARDWARE telemetry.
DRIVE_CHANNEL = 2
LIDAR_REQUEST_CHANNEL = 5
LIDAR_HEARTBEAT_CHANNEL = 8
DRIVE_LINK_MAGIC = b"ORCD"
DRIVE_LINK_VERSION = 4
DRIVE_LINK_HEADER_SIZE = 24
DRIVE_KIND_CMD = 3
DRIVE_KIND_ARM = 4
DRIVE_KIND_STOP = 5
DRIVE_KIND_SET_SOURCE = 9
STOP_SUPERSEDED_KINDS = frozenset((DRIVE_KIND_CMD, DRIVE_KIND_ARM, DRIVE_KIND_SET_SOURCE))


class RelayError(RuntimeError):
    """The local relay cannot safely continue its current session."""


class RelayDisconnected(RelayError):
    """USB, IPC, or the ROS observer ended; reconnect requires an operator."""


class RelayProtocolError(RelayError):
    """IPC or record framing exceeded its fixed contract."""


class RelayBackpressureError(RelayError):
    """A bounded queue filled with records that cannot safely be discarded."""


@dataclass(frozen=True)
class IpcMessage:
    kind: int
    timestamp_ns: int
    payload: bytes


@dataclass(frozen=True)
class DeviceFrame:
    frame: bytes
    channel: int | None
    timestamp_ns: int


@dataclass(frozen=True)
class HostFrame:
    frame: bytes
    deadline: float
    channel: int
    drive_kind: int | None


def encode_ipc(kind: int, payload: bytes = b"", timestamp_ns: int = 0) -> bytes:
    if kind not in (IPC_DEVICE_RECORD, IPC_HOST_RECORD, IPC_OBSERVER_HEARTBEAT):
        raise ValueError("unknown IPC message kind")
    if not isinstance(payload, bytes) or len(payload) > MAX_IPC_PAYLOAD:
        raise ValueError("IPC payload must be bytes within the record bound")
    if kind == IPC_OBSERVER_HEARTBEAT and payload:
        raise ValueError("observer heartbeat has no payload")
    if type(timestamp_ns) is not int or not 0 <= timestamp_ns <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError("IPC timestamp must be a uint64")
    return IPC_HEADER.pack(
        IPC_MAGIC, IPC_VERSION, kind, len(payload), timestamp_ns
    ) + payload


class IpcDecoder:
    """Incremental decoder whose partial storage never exceeds one envelope."""

    def __init__(self):
        self._buffer = bytearray()
        self._expected_size: int | None = None

    def feed(self, data: bytes) -> list[IpcMessage]:
        if not isinstance(data, bytes):
            raise TypeError("IPC input must be bytes")
        messages: list[IpcMessage] = []
        for byte in data:
            self._buffer.append(byte)
            if len(self._buffer) == IPC_HEADER.size:
                magic, version, kind, length, _timestamp_ns = IPC_HEADER.unpack(
                    self._buffer
                )
                if magic != IPC_MAGIC or version != IPC_VERSION:
                    self.reset()
                    raise RelayProtocolError("bad IPC magic or version")
                if kind not in (
                    IPC_DEVICE_RECORD,
                    IPC_HOST_RECORD,
                    IPC_OBSERVER_HEARTBEAT,
                ):
                    self.reset()
                    raise RelayProtocolError("unknown IPC message kind")
                if length > MAX_IPC_PAYLOAD or (
                    kind == IPC_OBSERVER_HEARTBEAT and length != 0
                ):
                    self.reset()
                    raise RelayProtocolError("invalid IPC payload length")
                self._expected_size = IPC_HEADER.size + length
            if self._expected_size is not None and len(self._buffer) == self._expected_size:
                magic, version, kind, length, timestamp_ns = IPC_HEADER.unpack_from(
                    self._buffer
                )
                payload = bytes(self._buffer[IPC_HEADER.size:IPC_HEADER.size + length])
                if kind in (IPC_DEVICE_RECORD, IPC_HOST_RECORD) and (
                    not payload or not payload.endswith(b"\x00")
                ):
                    self.reset()
                    raise RelayProtocolError("record IPC payload lacks its delimiter")
                messages.append(IpcMessage(kind, timestamp_ns, payload))
                self._buffer.clear()
                self._expected_size = None
            if self._expected_size is not None and len(self._buffer) > self._expected_size:
                self.reset()
                raise RelayProtocolError("IPC envelope exceeded declared size")
        return messages

    def reset(self) -> None:
        self._buffer.clear()
        self._expected_size = None


class RecordAssembler:
    """Split CDC chunks into bounded delimiter-terminated records."""

    def __init__(self, partial_timeout_s: float = 0.1):
        if not math.isfinite(partial_timeout_s) or partial_timeout_s <= 0:
            raise ValueError("partial record timeout must be positive")
        self.partial_timeout_ns = int(partial_timeout_s * 1_000_000_000)
        self._frame = bytearray()
        self._started_ns: int | None = None

    def feed(self, data: bytes, received_ns: int) -> list[tuple[bytes, int]]:
        frames: list[tuple[bytes, int]] = []
        for byte in data:
            if not self._frame:
                self._started_ns = received_ns
            self._frame.append(byte)
            if byte == 0:
                first_byte_ns = (
                    self._started_ns
                    if self._started_ns is not None else received_ns
                )
                frames.append((bytes(self._frame), first_byte_ns))
                self._frame.clear()
                self._started_ns = None
            elif len(self._frame) >= MAX_ENCODED_FRAME:
                self.reset()
                raise RelayProtocolError("USB record exceeded encoded frame bound")
        return frames

    def expire(self, now_ns: int) -> None:
        if (self._started_ns is not None and
                now_ns - self._started_ns > self.partial_timeout_ns):
            self.reset()
            raise RelayProtocolError("USB partial record exceeded its deadline")

    def reset(self) -> None:
        self._frame.clear()
        self._started_ns = None


def _frame_metadata(
    frame: bytes, *, allow_observe_only: bool = False,
) -> tuple[int, int | None] | None:
    """Inspect queue metadata; this relay intentionally does not verify the HMAC."""
    if not frame.endswith(b"\x00") or len(frame) > MAX_ENCODED_FRAME:
        return None
    try:
        raw = _cobs_decode(frame[:-1])
    except ValueError:
        return None
    if len(raw) < HEADER_SIZE + TAG_SIZE or len(raw) > MAX_RAW_RECORD:
        return None
    magic, version, channel, flags, reserved, _epoch, _sequence, length = HEADER.unpack_from(raw)
    if (magic != MAGIC or version != VERSION
            or flags & ~HOST_FLAG_OBSERVE_ONLY or reserved
            or length > MAX_PAYLOAD
            or len(raw) != HEADER_SIZE + length + TAG_SIZE):
        return None
    if not 1 <= channel <= LIDAR_HEARTBEAT_CHANNEL:
        return None
    if flags and (not allow_observe_only or channel not in (
            DRIVE_CHANNEL, LIDAR_REQUEST_CHANNEL, LIDAR_HEARTBEAT_CHANNEL)):
        return None
    payload = raw[HEADER_SIZE:HEADER_SIZE + length]
    drive_kind = None
    if (channel == DRIVE_CHANNEL and len(payload) >= DRIVE_LINK_HEADER_SIZE
            and payload[:4] == DRIVE_LINK_MAGIC
            and payload[4] == DRIVE_LINK_VERSION):
        drive_kind = payload[5]
    return channel, drive_kind


def _host_frame_metadata(frame: bytes) -> tuple[int, int | None] | None:
    return _frame_metadata(frame, allow_observe_only=True)


def channel_from_frame(frame: bytes, *, allow_observe_only: bool = False) -> int | None:
    """Read the untrusted channel byte for queue priority; host verifies HMAC."""
    metadata = _frame_metadata(frame, allow_observe_only=allow_observe_only)
    return None if metadata is None else metadata[0]


class DeviceRecordQueue:
    """Bounded device-to-host queue that drops stale sensor data first."""

    def __init__(self, max_frames: int = DEVICE_QUEUE_FRAMES):
        if type(max_frames) is not int or max_frames < 1:
            raise ValueError("max_frames must be positive")
        self.max_frames = max_frames
        self.items: deque[DeviceFrame] = deque()
        self.dropped = 0

    def __len__(self) -> int:
        return len(self.items)

    @staticmethod
    def _lossy(item: DeviceFrame) -> bool:
        return item.channel is None or item.channel in LOSSY_CHANNELS

    def push(self, frame: bytes, channel: int | None, timestamp_ns: int) -> bool:
        if len(frame) > MAX_ENCODED_FRAME or not frame.endswith(b"\x00"):
            raise RelayProtocolError("device frame is not delimiter-terminated or bounded")
        item = DeviceFrame(frame, channel, timestamp_ns)
        if len(self.items) < self.max_frames:
            self.items.append(item)
            return True
        victim = next((i for i, pending in enumerate(self.items)
                       if self._lossy(pending)), None)
        if victim is None:
            if self._lossy(item):
                self.dropped += 1
                return False
            raise RelayBackpressureError(
                "device control queue is full; closing the session rather than dropping state"
            )
        del self.items[victim]
        self.dropped += 1
        self.items.append(item)
        return True

    def pop(self) -> DeviceFrame | None:
        return self.items.popleft() if self.items else None


def _prepare_socket_root(temp_dir: str | os.PathLike[str]) -> Path:
    try:
        base = Path(temp_dir).expanduser().resolve(strict=True)
    except OSError as error:
        raise RelayProtocolError(f"temporary directory is unavailable: {error}") from error
    root = base / "agv"
    try:
        info = os.lstat(root)
    except FileNotFoundError:
        root.mkdir(mode=0o700)
        info = os.lstat(root)
    if stat.S_ISLNK(info.st_mode) or not stat.S_ISDIR(info.st_mode):
        raise RelayProtocolError("IPC directory must be a real directory, not a symlink")
    if info.st_uid != os.getuid():
        raise RelayProtocolError("IPC directory is owned by another user")
    os.chmod(root, 0o700)
    return root


class PrivateUnixListener:
    """One-client AF_UNIX listener inside a private, owner-only directory."""

    def __init__(self, temp_dir: str | os.PathLike[str], name: str = "full-usb.sock"):
        if (not name or name in (".", "..") or "/" in name or "\x00" in name):
            raise RelayProtocolError("socket name must be a single path component")
        self.root = _prepare_socket_root(temp_dir)
        self.path = str(self.root / name)
        self.server: socket.socket | None = None
        self._identity: tuple[int, int] | None = None
        self._remove_stale_socket()
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            server.bind(self.path)
            os.chmod(self.path, 0o600, follow_symlinks=False)
            info = os.lstat(self.path)
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.getuid():
                raise RelayProtocolError("IPC socket was replaced during creation")
            self._identity = (info.st_dev, info.st_ino)
            server.listen(1)
            server.setblocking(False)
            self.server = server
        except Exception:
            server.close()
            try:
                os.unlink(self.path)
            except OSError:
                pass
            raise

    @property
    def mode(self) -> int:
        return stat.S_IMODE(os.lstat(self.path).st_mode)

    def _remove_stale_socket(self) -> None:
        try:
            info = os.lstat(self.path)
        except FileNotFoundError:
            return
        if stat.S_ISLNK(info.st_mode) or not stat.S_ISSOCK(info.st_mode):
            raise RelayProtocolError("refusing to replace a non-socket IPC path")
        if info.st_uid != os.getuid():
            raise RelayProtocolError("refusing to remove another user's IPC socket")
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        probe.settimeout(0.25)
        try:
            result = probe.connect_ex(self.path)
        except OSError as error:
            result = error.errno or errno.EIO
        finally:
            probe.close()
        if result == 0:
            raise RelayProtocolError("another Full USB relay already owns this socket")
        if result not in (errno.ECONNREFUSED, errno.ENOENT):
            raise RelayProtocolError(f"cannot verify stale IPC socket: errno {result}")
        try:
            current = os.lstat(self.path)
        except FileNotFoundError:
            return
        if ((current.st_dev, current.st_ino) != (info.st_dev, info.st_ino) or
                not stat.S_ISSOCK(current.st_mode)):
            raise RelayProtocolError("IPC path changed while checking a stale socket")
        os.unlink(self.path)

    @staticmethod
    def _same_user(connection: socket.socket) -> bool:
        if not hasattr(socket, "SO_PEERCRED"):
            return True
        credentials = connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
        _pid, uid, _gid = struct.unpack("3i", credentials)
        return uid == os.getuid()

    def accept_one(self, active_client: socket.socket | None = None) -> socket.socket | None:
        if self.server is None:
            return None
        accepted = None
        for _ in range(4):
            try:
                connection, _address = self.server.accept()
            except BlockingIOError:
                break
            except OSError as error:
                if error.errno in (errno.EBADF, errno.EINVAL):
                    break
                raise
            if active_client is not None or accepted is not None:
                connection.close()
                continue
            if not self._same_user(connection):
                connection.close()
                continue
            connection.setblocking(False)
            accepted = connection
        return accepted

    def close(self) -> None:
        if self.server is not None:
            self.server.close()
            self.server = None
        if self._identity is not None:
            try:
                info = os.lstat(self.path)
                if ((info.st_dev, info.st_ino) == self._identity and
                        stat.S_ISSOCK(info.st_mode)):
                    os.unlink(self.path)
            except FileNotFoundError:
                pass
            self._identity = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class UsbRelay:
    """One CDC reader/writer and one local client with bounded queues."""

    def __init__(
        self,
        client: socket.socket,
        port,
        *,
        listener: PrivateUnixListener | None = None,
        observer_timeout_s: float = DEFAULT_OBSERVER_TIMEOUT_S,
        write_deadline_s: float = DEFAULT_WRITE_DEADLINE_S,
        monotonic=time.monotonic,
        monotonic_ns=time.monotonic_ns,
    ):
        if (not math.isfinite(observer_timeout_s) or observer_timeout_s <= 0 or
                not math.isfinite(write_deadline_s) or write_deadline_s <= 0):
            raise ValueError("relay deadlines must be positive")
        self.client = client
        self.client.setblocking(False)
        self.port = port
        self.listener = listener
        self.observer_timeout_s = observer_timeout_s
        self.write_deadline_s = write_deadline_s
        self.monotonic = monotonic
        self.monotonic_ns = monotonic_ns
        self.decoder = IpcDecoder()
        self.assembler = RecordAssembler()
        self.device_queue = DeviceRecordQueue()
        self.host_queue: deque[HostFrame] = deque()
        self.current_usb_frame: bytes | None = None
        self.current_usb_offset = 0
        self.current_usb_deadline = 0.0
        self.current_ipc_frame: bytes | None = None
        self.current_ipc_offset = 0
        self.connected_at = monotonic()
        self.last_observer: float | None = None
        self.closed = False
        self.dropped_device_frames = 0

    def _read_client(self) -> None:
        # Bound per-turn work even if a local peer continuously floods frames.
        for _ in range(4):
            try:
                data = self.client.recv(4096)
            except BlockingIOError:
                return
            except OSError as error:
                raise RelayDisconnected(f"local IPC read failed: {error}") from error
            if not data:
                raise RelayDisconnected("ROS IPC client disconnected")
            for message in self.decoder.feed(data):
                now = self.monotonic()
                if message.kind == IPC_OBSERVER_HEARTBEAT:
                    self.last_observer = now
                elif message.kind == IPC_HOST_RECORD:
                    if (self.last_observer is None or
                            now - self.last_observer > self.observer_timeout_s):
                        raise RelayDisconnected("ROS observer heartbeat expired")
                    if (not message.payload.endswith(b"\x00") or
                            message.payload.count(b"\x00") != 1):
                        raise RelayProtocolError("host payload must be one complete COBS record")
                    metadata = _host_frame_metadata(message.payload)
                    if metadata is None or metadata[0] == 1:
                        raise RelayProtocolError(
                            "host payload is not a bounded operational USB record"
                        )
                    channel, drive_kind = metadata
                    if channel == DRIVE_CHANNEL and drive_kind == DRIVE_KIND_CMD:
                        self._drop_queued_drive_kinds(frozenset((DRIVE_KIND_CMD,)))
                    elif channel == DRIVE_CHANNEL and drive_kind == DRIVE_KIND_STOP:
                        self._drop_queued_drive_kinds(STOP_SUPERSEDED_KINDS)
                    if len(self.host_queue) >= HOST_QUEUE_FRAMES:
                        raise RelayBackpressureError(
                            "host-to-USB command queue is full; closing the session"
                        )
                    self.host_queue.append(HostFrame(
                        message.payload, now + self.write_deadline_s,
                        channel, drive_kind,
                    ))
                else:
                    raise RelayProtocolError("device records are server-to-client only")

    def _write_usb(self) -> None:
        now = self.monotonic()
        if self.current_usb_frame is None and self.host_queue:
            item = self.host_queue.popleft()
            self.current_usb_frame = item.frame
            self.current_usb_deadline = item.deadline
            self.current_usb_offset = 0
        if self.current_usb_frame is None:
            return
        if now > self.current_usb_deadline:
            raise RelayDisconnected("USB partial write exceeded its deadline")
        remaining = self.current_usb_frame[self.current_usb_offset:]
        timeout_ms = max(
            1, min(10, int((self.current_usb_deadline - now) * 1000))
        )
        try:
            written = self.port.write_chunk(remaining, timeout_ms)
        except Exception as error:
            raise RelayDisconnected(f"USB write failed: {error}") from error
        if type(written) is not int or written < 0 or written > len(remaining):
            raise RelayProtocolError("USB write returned an invalid byte count")
        self.current_usb_offset += written
        if self.current_usb_offset == len(self.current_usb_frame):
            self.current_usb_frame = None
            self.current_usb_offset = 0

    def _drop_queued_drive_kinds(self, kinds: frozenset[int]) -> None:
        """Discard only not-yet-started USB frames superseded by newer authority."""
        self.host_queue = deque(
            item for item in self.host_queue
            if item.channel != DRIVE_CHANNEL or item.drive_kind not in kinds
        )

    def _read_usb(self, timeout_ms: int) -> None:
        now_ns = self.monotonic_ns()
        self.assembler.expire(now_ns)
        try:
            chunk = self.port.read_chunk(timeout_ms)
        except Exception as error:
            raise RelayDisconnected(f"USB read failed: {error}") from error
        if not isinstance(chunk, bytes):
            raise RelayProtocolError("CDC read_chunk must return bytes")
        if not chunk:
            return
        received_ns = self.monotonic_ns()
        for frame, first_byte_ns in self.assembler.feed(chunk, received_ns):
            channel = channel_from_frame(frame)
            previous_drops = self.device_queue.dropped
            self.device_queue.push(frame, channel, first_byte_ns)
            self.dropped_device_frames += self.device_queue.dropped - previous_drops

    def _write_client(self) -> None:
        if self.current_ipc_frame is None:
            item = self.device_queue.pop()
            if item is None:
                return
            self.current_ipc_frame = encode_ipc(
                IPC_DEVICE_RECORD, item.frame, timestamp_ns=item.timestamp_ns
            )
            self.current_ipc_offset = 0
        try:
            written = self.client.send(
                self.current_ipc_frame[self.current_ipc_offset:]
            )
        except BlockingIOError:
            return
        except OSError as error:
            raise RelayDisconnected(f"local IPC write failed: {error}") from error
        if written <= 0:
            raise RelayDisconnected("local IPC write returned zero bytes")
        self.current_ipc_offset += written
        if self.current_ipc_offset == len(self.current_ipc_frame):
            self.current_ipc_frame = None
            self.current_ipc_offset = 0

    def step(self, *, read_timeout_ms: int = 10) -> None:
        if self.closed:
            raise RelayDisconnected("relay is already closed")
        if not 0 <= read_timeout_ms <= 100:
            raise ValueError("USB poll timeout must be between 0 and 100 ms")
        try:
            if self.listener is not None:
                self.listener.accept_one(active_client=self.client)
            self._read_client()
            now = self.monotonic()
            observer_reference = (
                self.last_observer if self.last_observer is not None
                else self.connected_at
            )
            if now - observer_reference > self.observer_timeout_s:
                raise RelayDisconnected("ROS observer heartbeat expired")
            self._write_usb()
            self._read_usb(read_timeout_ms)
            self._write_client()
        except Exception:
            self.close()
            raise

    def run(self) -> None:
        try:
            while True:
                self.step(read_timeout_ms=10)
        finally:
            self.close()

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self.client.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.client.close()
        except OSError:
            pass
        try:
            self.port.close()
        except Exception:
            pass


def _read_exact(connection: socket.socket, count: int) -> bytes:
    result = bytearray()
    while len(result) < count:
        chunk = connection.recv(count - len(result))
        if not chunk:
            raise RelayDisconnected("IPC self-test peer disconnected")
        result.extend(chunk)
    return bytes(result)


def run_ipc_selftest_server(
    temp_dir: str | os.PathLike[str],
    name: str = "usb-ipc-selftest.sock",
    timeout_s: float = 60.0,
) -> None:
    if not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("self-test timeout must be positive")
    with PrivateUnixListener(temp_dir, name) as listener:
        print(f"Waiting for PRoot IPC self-test on {listener.path}", flush=True)
        deadline = time.monotonic() + timeout_s
        client = None
        while client is None and time.monotonic() < deadline:
            client = listener.accept_one()
            if client is None:
                time.sleep(0.025)
        if client is None:
            raise RelayDisconnected("IPC self-test client did not connect before timeout")
        try:
            client.settimeout(2.0)
            nonce = secrets.token_bytes(16)
            client.sendall(b"AGVTEST" + nonce)
            if _read_exact(client, len(nonce)) != nonce:
                raise RelayProtocolError("IPC self-test nonce did not round-trip")
            client.sendall(b"OK" + nonce)
            print("IPC self-test passed: one client, private socket, nonce round-trip")
        finally:
            client.close()


def run_ipc_selftest_client(path: str | os.PathLike[str]) -> None:
    connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        connection.settimeout(3.0)
        connection.connect(str(path))
        challenge = _read_exact(connection, 23)
        if not challenge.startswith(b"AGVTEST"):
            raise RelayProtocolError("IPC self-test challenge is malformed")
        nonce = challenge[7:]
        connection.sendall(nonce)
        reply = _read_exact(connection, 18)
        if reply != b"OK" + nonce:
            raise RelayProtocolError("IPC self-test response is malformed")
        print("IPC self-test passed: PRoot reached the Termux socket")
    finally:
        connection.close()


def cli(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    server = commands.add_parser("ipc-selftest-server")
    server.add_argument("--socket-name", default="usb-ipc-selftest.sock")
    server.add_argument("--timeout", type=float, default=60.0)
    client = commands.add_parser("ipc-selftest-client")
    client.add_argument("--socket", required=True)
    args = parser.parse_args(argv)
    if args.command == "ipc-selftest-server":
        temp_dir = os.environ.get("TMPDIR", tempfile.gettempdir())
        run_ipc_selftest_server(temp_dir, args.socket_name, args.timeout)
    else:
        run_ipc_selftest_client(args.socket)
    return 0


if __name__ == "__main__":
    raise SystemExit(cli())
