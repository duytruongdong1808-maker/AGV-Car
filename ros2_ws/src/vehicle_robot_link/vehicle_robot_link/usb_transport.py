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

"""Authenticated, bounded ROS-side client for the Termux USB relay IPC."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import socket
import time
from typing import Callable

from vehicle_lidar.usb_relay import (
    DEVICE_QUEUE_FRAMES,
    HOST_QUEUE_FRAMES,
    IPC_DEVICE_RECORD,
    IPC_HOST_RECORD,
    IPC_OBSERVER_HEARTBEAT,
    IpcDecoder,
    RelayProtocolError,
    encode_ipc,
)
from vehicle_lidar.usb_wire import (
    BOOT_CAPS,
    Channel,
    HOST_FLAG_OBSERVE_ONLY,
    LIDAR_REQUEST,
    Record,
    StreamDecoder,
    derive_usb_key,
    encode_record,
)
from vehicle_robot_link.drive_link import (
    HEADER as DRIVE_LINK_HEADER,
    PAYLOAD_SIZES as DRIVE_LINK_PAYLOAD_SIZES,
    TAG_SIZE as DRIVE_LINK_TAG_SIZE,
    VERSION as DRIVE_LINK_VERSION,
    Kind,
)


REQUIRED_CAPABILITIES = 0x3F
STATE_PROOF_BYTES = 8
STATE_PROOF_MAX_AGE_NS = 150_000_000
STATUS_DRIVE_KEY_PRESENT = 1 << 0
STATUS_HARDWARE_PROFILE_VALID = 1 << 1
STATUS_DIAGNOSTIC_ONLY = 1 << 2
STATUS_DRIVE_CALIBRATION_READY = 1 << 3
KNOWN_STATUS_FLAGS = 0x0F
MAX_IPC_READ_BYTES = 65536
MAX_MESSAGES_PER_POLL = DEVICE_QUEUE_FRAMES
MAX_QUEUED_EVENTS = 64
MAX_DEVICE_RECORD_AGE_NS = 1_500_000_000
MAX_FUTURE_TIMESTAMP_NS = 100_000_000
OBSERVER_HEARTBEAT_PERIOD_NS = 100_000_000


class UsbTransportError(OSError):
    """The private USB relay session can no longer be trusted."""


class UsbTransportNotReady(UsbTransportError):
    """No authenticated Full USB BOOT_CAPS has been accepted yet."""


@dataclass(frozen=True)
class ReceivedPacket:
    """One authenticated inner Drive Link datagram and its relay timestamp."""

    data: bytes
    received_monotonic_ns: int


@dataclass(frozen=True)
class ReceivedRecord:
    """An authenticated non-DRIVE record with its first-byte relay timestamp."""

    record: Record
    received_monotonic_ns: int


@dataclass(frozen=True)
class BootCapabilities:
    """Validated identity and Full USB capabilities for this boot/epoch."""

    boot_id: int
    build_id: str
    capabilities: int
    status_flags: int
    epoch: int


@dataclass
class _Outbound:
    """One already framed IPC envelope, retaining the exact short-write offset."""

    data: bytes
    offset: int = 0
    heartbeat: bool = False
    drive_kind: Kind | None = None
    record_channel: Channel | None = None
    lidar_action_code: int | None = None


_STOP_SUPERSEDED_KINDS = frozenset((Kind.CMD, Kind.ARM, Kind.SET_SOURCE))


def _drive_kind_from_packet(packet: bytes) -> Kind | None:
    """Read a structurally valid packet type for queue coalescing only."""
    if len(packet) < DRIVE_LINK_HEADER.size + DRIVE_LINK_TAG_SIZE:
        return None
    magic, version, kind_value, reserved, _session, _sequence, size, tail = (
        DRIVE_LINK_HEADER.unpack_from(packet)
    )
    if magic != b"ORCD" or version != DRIVE_LINK_VERSION or reserved or tail:
        return None
    try:
        kind = Kind(kind_value)
    except ValueError:
        return None
    if (size != DRIVE_LINK_PAYLOAD_SIZES[kind]
            or len(packet) != DRIVE_LINK_HEADER.size + size + DRIVE_LINK_TAG_SIZE):
        return None
    return kind


class UsbIpcTransport:
    """Single-use, no-reconnect transport over one private AF_UNIX stream.

    It never opens USB or a network socket. The Termux relay owns CDC and only
    forwards records while this observer sends its local IPC heartbeat.
    """

    def __init__(
        self,
        secret: bytes,
        socket_path: str,
        *,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
        connection: socket.socket | None = None,
        observe_only: bool = True,
    ) -> None:
        self._clock_ns = monotonic_ns
        self._observe_only = bool(observe_only)
        self._usb_key = derive_usb_key(secret)
        self._decoder = StreamDecoder(self._usb_key)
        self._ipc = IpcDecoder()
        self._outbound: deque[_Outbound] = deque()
        self._received: deque[ReceivedPacket] = deque()
        self._events: deque[ReceivedRecord] = deque()
        self._sock = connection
        self._closed = False
        self._disconnect_reason: str | None = None
        self._caps: BootCapabilities | None = None
        self._host_seq = 1
        self._last_observer_ns = -1
        self._last_lidar_heartbeat_ns = -1
        self._state_proof: tuple[bytes, int] | None = None
        self._heartbeat_pending: tuple[bytes, int] | None = None
        self._clock_anchor: tuple[int, int, int] | None = None
        self._last_outer_seq: int | None = None
        self._drops = 0
        self._rejected = 0
        self._stale = 0
        self._gaps = 0
        self._sequence_reorders = 0
        self._reconnect_count = 0

        try:
            if self._sock is None:
                self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                self._sock.settimeout(0.25)
                self._sock.connect(socket_path)
            self._sock.setblocking(False)
        except OSError as error:
            if self._sock is not None:
                self._sock.close()
            self._sock = None
            self._closed = True
            self._disconnect_reason = f"local relay connect failed: {error}"
            raise UsbTransportError(self._disconnect_reason) from error

    @property
    def ready(self) -> bool:
        return self._caps is not None and not self.disconnected

    @property
    def connected(self) -> bool:
        return self._sock is not None and not self.disconnected

    @property
    def disconnected(self) -> bool:
        return self._closed or self._disconnect_reason is not None

    @property
    def disconnect_reason(self) -> str | None:
        return self._disconnect_reason

    @property
    def capabilities(self) -> BootCapabilities | None:
        return self._caps

    def _fail(self, reason: str) -> None:
        if self._disconnect_reason is None:
            self._disconnect_reason = reason
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        self._received.clear()
        self._events.clear()
        self._outbound.clear()

    def _queue(
        self, data: bytes, *, heartbeat: bool = False,
        drive_kind: Kind | None = None,
        record_channel: Channel | None = None,
        lidar_action_code: int | None = None,
    ) -> bool:
        if drive_kind == Kind.CMD:
            self._drop_unstarted_drive_kinds(frozenset((Kind.CMD,)))
        elif drive_kind == Kind.STOP:
            self._drop_unstarted_drive_kinds(_STOP_SUPERSEDED_KINDS)
            self._drop_unstarted_lidar_starts()
        if record_channel == Channel.LIDAR_REQUEST and lidar_action_code == 2:
            self._drop_unstarted_lidar_starts()
        if len(self._outbound) >= HOST_QUEUE_FRAMES:
            if heartbeat:
                return False
            self._fail("bounded host queue is full")
            raise UsbTransportError(self._disconnect_reason or "host queue is full")
        self._outbound.append(
            _Outbound(
                data, heartbeat=heartbeat, drive_kind=drive_kind,
                record_channel=record_channel,
                lidar_action_code=lidar_action_code,
            )
        )
        return True

    def _drop_unstarted_drive_kinds(self, kinds: frozenset[Kind]) -> None:
        """Remove superseded IPC envelopes without truncating a partial frame."""
        self._outbound = deque(
            item for item in self._outbound
            if item.offset > 0 or item.drive_kind not in kinds
        )

    def _drop_unstarted_lidar_starts(self) -> None:
        """Let an explicit STOP supersede an unsent USB LiDAR START."""
        self._outbound = deque(
            item for item in self._outbound
            if item.offset > 0 or item.lidar_action_code != 1
        )

    def _flush(self) -> None:
        if self._sock is None:
            if self._disconnect_reason is not None:
                raise UsbTransportError(self._disconnect_reason)
            return
        for _ in range(HOST_QUEUE_FRAMES * 2):
            if not self._outbound:
                return
            item = self._outbound[0]
            try:
                count = self._sock.send(item.data[item.offset:])
            except (BlockingIOError, InterruptedError):
                return
            except OSError as error:
                self._fail(f"local relay write failed: {error}")
                raise UsbTransportError(self._disconnect_reason or str(error)) from error
            if count <= 0:
                self._fail("local relay closed during write")
                raise UsbTransportError(self._disconnect_reason or "relay closed")
            item.offset += count
            if item.offset == len(item.data):
                self._outbound.popleft()
            else:
                return

    def _observer_heartbeat(self, now_ns: int) -> None:
        if self.disconnected or self._sock is None:
            return
        if (self._last_observer_ns >= 0 and
                now_ns - self._last_observer_ns < OBSERVER_HEARTBEAT_PERIOD_NS):
            return
        envelope = encode_ipc(IPC_OBSERVER_HEARTBEAT, timestamp_ns=now_ns)
        if self._queue(envelope, heartbeat=True):
            self._last_observer_ns = now_ns

    def send(self, packet: bytes) -> bool:
        """Wrap one existing ORCD packet in an authenticated outer DRIVE record."""
        if not isinstance(packet, bytes) or not packet:
            raise ValueError("Drive Link packet must be nonempty bytes")
        kind = _drive_kind_from_packet(packet)
        if kind in (Kind.HELLO, Kind.JOIN):
            self._state_proof = None
            self._heartbeat_pending = None
            self._clock_anchor = None
        if kind in _STOP_SUPERSEDED_KINDS:
            proof = self._fresh_state_proof()
            if proof is None:
                return False
            packet += proof
        return self._send_record(Channel.DRIVE, packet, kind)

    def _fresh_state_proof(self) -> bytes | None:
        if self._state_proof is not None:
            tag, received_ns = self._state_proof
            if 0 <= self._clock_ns() - received_ns < STATE_PROOF_MAX_AGE_NS:
                return tag
        return None

    def service_lidar_heartbeat(self) -> None:
        now_ns = self._clock_ns()
        if self.disconnected or not self.ready:
            return
        proof = self._fresh_state_proof()
        if proof is not None and (self._last_lidar_heartbeat_ns < 0 or
                                  now_ns - self._last_lidar_heartbeat_ns >= 200_000_000):
            if self._heartbeat_pending is not None and self._heartbeat_pending[0] == proof:
                return
            try:
                self._send_record(Channel.LIDAR_HEARTBEAT, proof, None)
            except UsbTransportError:
                return  # Transport failure is handled by the drive guard.
            self._heartbeat_pending = (proof, now_ns)
            self._last_lidar_heartbeat_ns = now_ns

    def capture_earliest_at(self, sample_us: int, now: float) -> float | None:
        """Conservative host time bound from a nonce-bound board-clock round trip."""
        if self._clock_anchor is None:
            return None
        board_us, sent_ns, received_ns = self._clock_anchor
        if not 0 <= now - received_ns / 1e9 <= 1.0:
            return None
        delta_us = (sample_us - board_us + 0x80000000) % 0x100000000 - 0x80000000
        if abs(delta_us) > 2_000_000:
            return None
        minimum = sent_ns / 1e9 + delta_us / 1e6 * (0.999 if delta_us >= 0 else 1.001)
        return minimum if minimum <= now else None

    def send_channel(self, channel: Channel, payload: bytes) -> bool:
        """Send a bounded host control channel through the same USB writer."""
        if channel != Channel.LIDAR_REQUEST:
            raise ValueError("host may send only the LIDAR_REQUEST non-DRIVE channel")
        if not isinstance(payload, bytes) or len(payload) != LIDAR_REQUEST.size:
            raise ValueError("LiDAR request payload must be exactly 15 bytes")
        request_id, _generation, action, target_millihz = LIDAR_REQUEST.unpack(payload)
        if (not request_id or (action == 1 and not 5000 <= target_millihz <= 6000)
                or (action == 2 and target_millihz != 0) or action not in (1, 2)):
            raise ValueError("LiDAR request fields are unsupported")
        return self._send_record(channel, payload, None)

    def _send_record(
        self, channel: Channel, payload: bytes, drive_kind: Kind | None,
    ) -> bool:
        if self.disconnected:
            raise UsbTransportError(self._disconnect_reason or "transport is closed")
        if not self.ready:
            raise UsbTransportNotReady("authenticated BOOT_CAPS is not available")
        if self._host_seq >= 0xFFFFFFFF:
            self._fail("outer USB sequence exhausted; reconnect requires an operator")
            raise UsbTransportError(self._disconnect_reason or "outer sequence exhausted")
        record = Record(
            channel, self._caps.epoch, self._host_seq, payload,
            flags=HOST_FLAG_OBSERVE_ONLY if self._observe_only else 0,
        )
        frame = encode_record(record, self._usb_key)
        envelope = encode_ipc(IPC_HOST_RECORD, frame)
        lidar_action_code = payload[12] if channel == Channel.LIDAR_REQUEST else None
        self._queue(
            envelope,
            drive_kind=drive_kind,
            record_channel=channel,
            lidar_action_code=lidar_action_code,
        )
        self._host_seq += 1
        self._flush()
        return not self.disconnected

    def recv(self) -> ReceivedPacket | None:
        """Return the next authenticated DRIVE payload without blocking."""
        if self.disconnected:
            raise UsbTransportError(self._disconnect_reason or "transport is closed")
        now_ns = self._clock_ns()
        self._observer_heartbeat(now_ns)
        self._flush()
        if not self._received:
            self._poll_input(now_ns)
        return self._received.popleft() if self._received else None

    def _poll_input(self, now_ns: int) -> None:
        if self._sock is None:
            return
        total = 0
        messages_seen = 0
        for _ in range(MAX_MESSAGES_PER_POLL):
            try:
                chunk = self._sock.recv(min(8192, MAX_IPC_READ_BYTES - total))
            except (BlockingIOError, InterruptedError):
                break
            except OSError as error:
                self._fail(f"local relay read failed: {error}")
                raise UsbTransportError(self._disconnect_reason or str(error)) from error
            if not chunk:
                self._fail("local relay closed the session")
                raise UsbTransportError(self._disconnect_reason or "relay closed")
            total += len(chunk)
            try:
                messages = self._ipc.feed(chunk)
            except RelayProtocolError as error:
                self._fail(f"invalid relay IPC: {error}")
                raise UsbTransportError(self._disconnect_reason or str(error)) from error
            for message in messages:
                messages_seen += 1
                if messages_seen > MAX_MESSAGES_PER_POLL:
                    self._fail("IPC message burst exceeded poll bound")
                    raise UsbTransportError(self._disconnect_reason or "poll bound exceeded")
                if message.kind != IPC_DEVICE_RECORD:
                    self._fail("unexpected message from device-side relay")
                    raise UsbTransportError(self._disconnect_reason or "unexpected IPC kind")
                if not message.payload.endswith(b"\x00"):
                    self._fail("relay record lacks its COBS delimiter")
                    raise UsbTransportError(self._disconnect_reason or "bad USB delimiter")
                age_ns = now_ns - message.timestamp_ns
                if (message.timestamp_ns <= 0 or age_ns < -MAX_FUTURE_TIMESTAMP_NS):
                    self._stale += 1
                    continue
                if age_ns > MAX_DEVICE_RECORD_AGE_NS:
                    self._stale += 1
                    continue
                previous_reorders = self._decoder.sequence_reorders
                records = self._decoder.feed(message.payload)
                self._sequence_reorders += (
                    self._decoder.sequence_reorders - previous_reorders
                )
                if len(records) != 1:
                    self._rejected += 1
                    continue
                record = records[0]
                self._accept_record(record, message.timestamp_ns)
            if total >= MAX_IPC_READ_BYTES:
                break
        self._flush()

    def _accept_record(self, record: Record, received_ns: int) -> None:
        # The authority bit is host-to-device metadata only. Device records
        # must never echo it or claim a host mode of their own.
        if record.flags != 0:
            self._fail("device record contains host-only authority flags")
            raise UsbTransportError(self._disconnect_reason or "device flags invalid")
        if record.channel == Channel.BOOT_CAPS:
            if not record.authenticated or self._caps is not None:
                self._fail("BOOT_CAPS must be authenticated and appear once per connection")
                raise UsbTransportError(self._disconnect_reason or "invalid BOOT_CAPS")
            if len(record.payload) != BOOT_CAPS.size:
                self._fail("BOOT_CAPS has the wrong payload size")
                raise UsbTransportError(self._disconnect_reason or "invalid BOOT_CAPS size")
            board, version, reserved, boot_id, build, capabilities, flags = BOOT_CAPS.unpack(
                record.payload
            )
            if board != 0x4B32 or version != 1 or reserved != 0 or boot_id == 0:
                self._fail("BOOT_CAPS target identity is not ORC_K2 protocol v1")
                raise UsbTransportError(self._disconnect_reason or "wrong target identity")
            if capabilities & REQUIRED_CAPABILITIES != REQUIRED_CAPABILITIES:
                self._fail("BOOT_CAPS is missing a required Full USB capability")
                raise UsbTransportError(self._disconnect_reason or "missing capability")
            if flags & ~KNOWN_STATUS_FLAGS:
                self._fail("BOOT_CAPS contains unknown status bits")
                raise UsbTransportError(self._disconnect_reason or "unknown status bit")
            if not flags & STATUS_DRIVE_KEY_PRESENT:
                self._fail("BOOT_CAPS says the drive secret is not provisioned")
                raise UsbTransportError(self._disconnect_reason or "drive key unavailable")
            if not flags & STATUS_HARDWARE_PROFILE_VALID:
                self._fail("BOOT_CAPS says the hardware profile is invalid")
                raise UsbTransportError(self._disconnect_reason or "hardware profile invalid")
            if flags & STATUS_DIAGNOSTIC_ONLY:
                self._fail("diagnostic-only firmware cannot own the Full USB drive link")
                raise UsbTransportError(self._disconnect_reason or "diagnostic-only firmware")
            try:
                build_id = build.split(b"\x00", 1)[0].decode("ascii")
            except UnicodeDecodeError as error:
                self._fail("BOOT_CAPS build identifier is not ASCII")
                raise UsbTransportError(self._disconnect_reason or "invalid build id") from error
            if not build_id or any(ord(char) < 0x20 or ord(char) > 0x7E for char in build_id):
                self._fail("BOOT_CAPS build identifier is empty or malformed")
                raise UsbTransportError(self._disconnect_reason or "invalid build id")
            self._caps = BootCapabilities(boot_id, build_id, capabilities, flags, record.epoch)
            self._host_seq = 1
            return
        if self._caps is None:
            self._fail("authenticated telemetry arrived before BOOT_CAPS")
            raise UsbTransportError(self._disconnect_reason or "BOOT_CAPS missing")
        if record.epoch != self._caps.epoch:
            self._fail("USB epoch changed without an operator reconnect")
            raise UsbTransportError(self._disconnect_reason or "epoch changed")
        if self._last_outer_seq is not None:
            delta = (record.seq - self._last_outer_seq) & 0xFFFFFFFF
            if delta > 1:
                self._gaps += delta - 1
        self._last_outer_seq = record.seq
        if record.channel == Channel.DRIVE:
            if len(self._received) >= DEVICE_QUEUE_FRAMES:
                self._fail("authenticated DRIVE receive queue is full")
                raise UsbTransportError(self._disconnect_reason or "drive queue full")
            if _drive_kind_from_packet(record.payload) == Kind.STATE:
                start = len(record.payload) - DRIVE_LINK_TAG_SIZE
                self._state_proof = (record.payload[start:start + STATE_PROOF_BYTES], received_ns)
            self._received.append(ReceivedPacket(record.payload, received_ns))
            return
        if record.channel == Channel.LIDAR_HEARTBEAT:
            pending = self._heartbeat_pending
            if (pending is not None and len(record.payload) == STATE_PROOF_BYTES + 4
                    and record.payload[:STATE_PROOF_BYTES] == pending[0]
                    and 0 <= received_ns - pending[1] < STATE_PROOF_MAX_AGE_NS):
                board_us = int.from_bytes(record.payload[STATE_PROOF_BYTES:], 'little')
                self._clock_anchor = (board_us, pending[1], received_ns)
                self._heartbeat_pending = None
            return
        if record.channel == Channel.HARDWARE:
            previous_hardware = next((index for index, item in enumerate(self._events)
                                      if item.record.channel == Channel.HARDWARE), None)
            if previous_hardware is not None:
                del self._events[previous_hardware]
                self._drops += 1
        if len(self._events) >= MAX_QUEUED_EVENTS:
            if record.channel in (Channel.SCAN, Channel.HARDWARE):
                victim = next((index for index, item in enumerate(self._events)
                               if item.record.channel in (Channel.SCAN, Channel.HARDWARE)), None)
                if victim is None:
                    self._drops += 1
                    return
                del self._events[victim]
                self._drops += 1
            else:
                self._fail("authenticated control-event queue is full")
                raise UsbTransportError(self._disconnect_reason or "event queue full")
        self._events.append(ReceivedRecord(record, received_ns))

    def take_events(self) -> tuple[ReceivedRecord, ...]:
        """Return queued non-DRIVE records for the ROS-side single dispatcher."""
        events = tuple(self._events)
        self._events.clear()
        return events

    def diagnostics(self) -> dict[str, int | bool | str | None]:
        """Expose bounded transport health on a separate diagnostics topic."""
        return {
            "connected": self.connected,
            "ready": self.ready,
            "disconnect_reason": self._disconnect_reason,
            "dropped_records": self._drops,
            "rejected_records": self._rejected,
            "stale_records": self._stale,
            "outer_sequence_gaps": self._gaps,
            "outer_sequence_reorders": self._sequence_reorders,
            "event_queue_depth": len(self._events),
            "drive_queue_depth": len(self._received),
            "outbound_queue_depth": len(self._outbound),
            "reconnect_count": self._reconnect_count,
        }

    def close(self) -> None:
        """Close this one-shot IPC session; a new connection needs operator action."""
        if self._closed:
            return
        self._closed = True
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        self._received.clear()
        self._events.clear()
        self._outbound.clear()
