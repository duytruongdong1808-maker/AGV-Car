"""Fail-closed USB authority transitions and recovery rules."""

import socket
import time

import pytest

from vehicle_lidar.usb_relay import IPC_DEVICE_RECORD, IPC_HOST_RECORD, IpcDecoder, encode_ipc
from vehicle_lidar.usb_wire import (
    BOOT_CAPS,
    Channel,
    HOST_FLAG_OBSERVE_ONLY,
    Record,
    StreamDecoder,
    derive_usb_key,
    encode_record,
)
from vehicle_robot_link.drive_link import COMMAND, State, decode, Kind
from vehicle_robot_link.session import DriveSession
from vehicle_robot_link.usb_guard import UsbDriveGuard, UsbGuardState
from vehicle_robot_link.usb_guard import valid_motion_readiness
from vehicle_robot_link.usb_transport import UsbIpcTransport


SECRET = b"0123456789abcdef0123456789abcdef"


def drive_sample(*, armed=False, motion_enabled=False, auto_locked=False):
    return {
        "version": 3,
        "linked": True,
        "armed": armed,
        "motion_enabled": motion_enabled,
        "auto_locked": auto_locked,
        "lease_age_ms": 10,
        "stop_reason": "none",
        "rtt_ms_p95": 10.0,
        "loss": 0.0,
        "state_age_s": 0.01,
        "boot_id": 7,
        "control_source": "rviz",
        "ps4_receiver_ready": True,
        "ps4_connected": True,
        "ps4_active": False,
    }


class CapturingTransport:
    ready = True
    connected = True
    disconnected = False

    def __init__(self):
        self.sent = []

    def send(self, packet):
        self.sent.append(packet)
        return True

    def recv(self):
        return None

    def close(self):
        return None


def test_observe_only_blocks_arm_auto_source_and_nonzero_at_final_guard():
    guard = UsbDriveGuard(observe_only=True)
    disarmed = drive_sample()
    guard.update(True, True, disarmed, now=1.0)

    assert guard.state is UsbGuardState.DISARMED
    assert not guard.request_arm(now=1.0)
    assert not guard.request_auto(True, now=1.0)
    assert not guard.request_source("ps4", now=1.0)
    assert not guard.allow_velocity((0.1, 0.0, 0.0), disarmed, now=1.0)
    assert guard.allow_velocity((0.0, 0.0, 0.0), disarmed, now=1.0)


def test_usb_loss_during_active_latches_until_fresh_disarm_and_explicit_arm():
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, drive_sample(), now=1.0)
    assert guard.request_arm(now=1.0)
    guard.update(True, True, drive_sample(armed=True), now=1.05)
    assert guard.state is UsbGuardState.ARMED
    assert guard.request_auto(True, now=1.05)
    active = drive_sample(armed=True, motion_enabled=True, auto_locked=True)
    guard.update(True, True, active, now=1.10)
    assert guard.state is UsbGuardState.ACTIVE
    assert not guard.allow_velocity((0.2, 0.0, 0.0), active, now=1.10)
    assert guard.allow_velocity(
        (0.2, 0.0, 0.0), active, now=1.10, navigation_ready=True,
    )

    guard.update(False, False, None, now=1.15)
    assert guard.state is UsbGuardState.FAULT_LATCHED
    assert guard.fault_reason == "usb_transport_lost"
    assert not guard.allow_velocity((0.2, 0.0, 0.0), active, now=1.16)
    assert not guard.request_arm(now=1.16)

    guard.update(True, True, drive_sample(), now=2.0)
    assert guard.state is UsbGuardState.FAULT_LATCHED
    assert guard.recovery_ready
    assert guard.request_arm(now=2.01)  # A new operator action is the recovery.
    assert guard.state is UsbGuardState.ARM_PENDING
    assert not guard.allow_velocity((0.2, 0.0, 0.0), active, now=2.02)


def test_stale_or_unlinked_drive_sample_never_establishes_disarmed_state():
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, drive_sample(), now=1.0)
    assert guard.state is UsbGuardState.DISARMED
    guard.update(True, True, None, now=1.1)
    assert guard.state is UsbGuardState.SYNCING
    assert not guard.request_arm(now=1.1)

    stale = drive_sample()
    stale["state_age_s"] = 1.001
    guard.update(True, True, stale, now=1.2)
    assert guard.state is UsbGuardState.SYNCING
    assert not guard.request_arm(now=1.2)


def test_arm_feedback_timeout_latches_and_does_not_retry_without_operator_action():
    guard = UsbDriveGuard(observe_only=False, arm_timeout_s=0.25)
    disarmed = drive_sample()
    guard.update(True, True, disarmed, now=1.0)
    assert guard.request_arm(now=1.0)
    guard.update(True, True, disarmed, now=1.25)
    assert guard.state is UsbGuardState.FAULT_LATCHED
    assert guard.fault_reason == "arm_feedback_timeout"
    assert not guard.request_arm(now=1.26)
    guard.update(True, True, disarmed, now=1.30)
    assert guard.state is UsbGuardState.FAULT_LATCHED
    assert guard.request_arm(now=1.31)
    assert guard.state is UsbGuardState.ARM_PENDING


def test_motion_readiness_requires_fresh_supervisor_proof():
    readiness = {
        "version": 1,
        "checked_at": 10.0,
        "motion_ready": True,
    }
    assert valid_motion_readiness(readiness, now=10.2)
    assert not valid_motion_readiness(readiness, now=10.251)
    assert not valid_motion_readiness(readiness, now=11.01)
    readiness["motion_ready"] = False
    assert not valid_motion_readiness(readiness, now=10.2)
    readiness["version"] = True
    assert not valid_motion_readiness(readiness, now=10.2)


def test_usb_stop_burst_is_requested_once_per_guard_transition():
    guard = UsbDriveGuard(observe_only=False)
    disarmed = drive_sample()
    guard.update(True, True, disarmed, now=1.0)
    assert guard.request_arm(now=1.0)
    guard.update(True, True, drive_sample(armed=True), now=1.05)
    assert guard.request_auto(True, now=1.05)
    guard.update(
        True, True, drive_sample(armed=True, motion_enabled=True, auto_locked=True),
        now=1.10,
    )

    assert guard.request_stop(now=1.11) is True
    assert guard.state is UsbGuardState.STOPPING
    assert guard.request_stop(now=1.12) is False


def test_drive_session_observe_only_refuses_arm_and_sends_stop_on_armed_feedback():
    now = [1.0]
    transport = CapturingTransport()
    session = DriveSession(
        SECRET, ("unused", 8771), lambda: now[0], transport=transport,
        observe_only=True,
    )
    session._session_id = 17
    session._outgoing_seq = 1
    session._deadline = 3.0
    session._state = State(7, 1, 1, 0x03, 0, 10, 0, 0, 0, 0, 0, 0, 0, 0)
    session._capture_age_at = 0.0
    session._capture_age_sampled_at = now[0]

    assert not session.arm()
    session.set_auto(True)
    session.set_command(0.2, 0.0, 0.0)
    assert session._send(Kind.ARM) == 0
    assert transport.sent == []
    session.tick()

    packets = [decode(SECRET, packet) for packet in transport.sent]
    assert packets
    assert packets[0].kind is Kind.STOP
    assert all(packet.kind is not Kind.ARM for packet in packets)
    assert all(packet.kind is not Kind.CMD for packet in packets)


def test_usb_session_requires_fresh_rviz_auto_proof_before_nonzero_storage():
    now = [1.0]
    session = DriveSession(
        SECRET, ("unused", 8771), lambda: now[0], transport=CapturingTransport(),
        require_auto_for_motion=True,
    )
    session._session_id = 17
    session._deadline = 3.0
    session._state = State(7, 1, 1, 0x03, 0, 10, 0, 0, 0, 0, 0, 0, 0, 0)
    session._capture_age_at = 0.0
    session._capture_age_sampled_at = now[0]

    session.set_auto(True)
    session.set_command(0.2, 0.0, 0.0)
    assert COMMAND.unpack(session._command)[:3] == (0.0, 0.0, 0.0)

    session._state = State(7, 2, 2, 0x1B, 0, 10, 0, 0, 0, 0, 0, 0, 0, 0)
    session.set_command(0.2, 0.0, 0.0)
    assert COMMAND.unpack(session._command)[:3] == pytest.approx((0.2, 0.0, 0.0))


def test_observe_only_transport_flag_is_authenticated_and_unknown_flags_reject():
    key = derive_usb_key(SECRET)
    record = Record(Channel.DRIVE, 7, 1, b"signed-drive", flags=HOST_FLAG_OBSERVE_ONLY)
    frame = encode_record(record, key)
    assert StreamDecoder(key).feed(frame) == [record]

    with pytest.raises(ValueError, match="unknown flags"):
        Record(Channel.DRIVE, 7, 2, b"drive", flags=0x80)


def test_usb_transport_repeats_observe_only_flag_on_authenticated_host_records():
    host, relay = socket.socketpair()
    now_ns = time.monotonic_ns()
    transport = UsbIpcTransport(
        SECRET, "unused", monotonic_ns=lambda: now_ns, connection=host,
        observe_only=True,
    )
    key = derive_usb_key(SECRET)
    try:
        caps = BOOT_CAPS.pack(
            0x4B32, 1, 0, 7, b"test-build".ljust(16, b"\x00"), 0x3F, 0x03,
        )
        relay.sendall(encode_ipc(
            IPC_DEVICE_RECORD,
            encode_record(Record(Channel.BOOT_CAPS, 7, 1, caps), key),
            now_ns,
        ))
        assert transport.recv() is None
        assert transport.ready
        assert transport.send(b"authenticated-drive")

        relay.setblocking(False)
        decoder = IpcDecoder()
        messages = []
        while True:
            try:
                messages.extend(decoder.feed(relay.recv(65536)))
            except BlockingIOError:
                break
        host_record = next(message for message in messages if message.kind == IPC_HOST_RECORD)
        decoded = StreamDecoder(key).feed(host_record.payload)
        assert len(decoded) == 1
        assert decoded[0].flags == HOST_FLAG_OBSERVE_ONLY
    finally:
        transport.close()
        relay.close()



def test_pending_arm_cannot_accept_feedback_after_deadline():
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, drive_sample(), now=1.0)
    assert guard.request_arm(now=1.0)
    guard.update(True, True, drive_sample(armed=True), now=1.25)
    assert guard.state == UsbGuardState.FAULT_LATCHED
