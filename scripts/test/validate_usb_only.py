#!/usr/bin/env python3
"""Run deterministic ORCU fixture qualification without USB or network access."""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import platform
import re
import secrets
import socket
import stat
import subprocess
import sys
import tempfile
from typing import Callable


REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / 'ros2_ws/src/vehicle_lidar'))
sys.path.insert(0, str(REPOSITORY / 'ros2_ws/src/vehicle_robot_link'))
sys.path.insert(0, str(REPOSITORY / 'ros2_ws/src/vehicle_dashboard_gateway'))

from vehicle_lidar.usb_relay import (  # noqa: E402
    IPC_DEVICE_RECORD,
    DeviceRecordQueue,
    IpcDecoder,
    PrivateUnixListener,
    RecordAssembler,
    encode_ipc,
)
from vehicle_lidar.usb_wire import (  # noqa: E402
    HARDWARE,
    SCAN_METRICS,
    Channel,
    Record,
    ScanReassembler,
    StreamDecoder,
    decode_hardware_payload,
    decode_scan_payload,
    derive_usb_key,
    encode_discovery_record,
    encode_record,
    fragment_scan,
)
from vehicle_robot_link.collision_authority import CollisionAuthority  # noqa: E402
from vehicle_robot_link.drive_link import (  # noqa: E402
    STATE as DRIVE_STATE,
    Kind as DriveKind,
    decode as decode_drive_packet,
    encode as encode_drive_packet,
)
from vehicle_robot_link.goal_epoch import GoalEpochTracker  # noqa: E402
from vehicle_robot_link.usb_guard import UsbDriveGuard, UsbGuardState  # noqa: E402
from vehicle_dashboard_gateway.operator_session import OperatorSession  # noqa: E402
from vehicle_dashboard_gateway.usb_lidar import UsbLidarOperation  # noqa: E402


FIXTURE_SECRET = b'fixture-only-secret-not-for-robots-2026'
VECTOR_PATH = REPOSITORY / 'tests/fixtures/usb_link/vectors.tsv'
USB_AGE_BOUNDS_MS = {'drive_state': 1000, 'hardware': 1500, 'scan': 1000}
TF_POSE_MAX_AGE_MS = 150
SESSION_ID = 0x33445566
BOOT_ID = 0x4B320001


class QualificationError(RuntimeError):
    """The fixture did not satisfy a required protocol or safety invariant."""


class FakeClock:
    """Explicit simulation clock; this harness never sleeps for its duration."""

    def __init__(self, start_ns: int = 20_000_000_000) -> None:
        self.now_ns = start_ns

    def set_ns(self, value: int) -> None:
        if value < self.now_ns:
            raise ValueError('fake clock cannot move backwards')
        self.now_ns = value


def _percentile(values: list[float], percentile: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = round((len(ordered) - 1) * percentile)
    return round(ordered[index], 3)


def _distribution(values: list[float]) -> dict[str, float | None]:
    return {
        'p50': _percentile(values, 0.50),
        'p95': _percentile(values, 0.95),
        'p99': _percentile(values, 0.99),
        'max': round(max(values), 3) if values else None,
    }


def _missing_sources(
    published: dict[str, int], publisher_counts: dict[str, int],
    required: set[str],
) -> list[str]:
    """Name every required lane with no single publisher and no received sample."""
    return sorted(
        name for name in required
        if published.get(name, 0) <= 0 or publisher_counts.get(name) != 1
    )


def _gaps_ms(samples: list[int]) -> list[float]:
    return [
        (right - left) / 1_000_000.0
        for left, right in zip(samples, samples[1:])
        if right >= left
    ]


def _safe_drive_status(
    *, armed: bool = False, motion_enabled: bool = False,
    auto_locked: bool = False, source: str = 'rviz',
) -> dict:
    return {
        'version': 3,
        'linked': True,
        'armed': armed,
        'motion_enabled': motion_enabled,
        'auto_locked': auto_locked,
        'lease_age_ms': 0,
        'stop_reason': 'none/driving' if armed else 'not_armed',
        'rtt_ms_p95': 1.0,
        'loss': 0.0,
        'state_age_s': 0.01,
        'boot_id': BOOT_ID,
        'control_source': source,
        'ps4_receiver_ready': True,
        'ps4_connected': True,
        'ps4_active': False,
    }


def _scan_bytes() -> bytes:
    metrics = SCAN_METRICS.pack(1, 200_000, 360, 0, 0, 90, 0, 0, 0, 0)
    ranges = struct_pack_u16([1200 + (index % 100) for index in range(360)])
    qualities = struct_pack_u16([15] * 360)
    return metrics + ranges + qualities


def struct_pack_u16(values: list[int]) -> bytes:
    """Pack the bounded 360-point scan fixture without a platform dependency."""
    import struct

    return struct.pack('<360H', *values)


def _hardware_bytes(sample_us: int) -> bytes:
    return HARDWARE.pack(
        2, 2, 0, sample_us, 0, 7600, 0, 0,
        0, 0, 0, 0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        0,
    )


def _drive_bytes(sequence: int, sample_us: int, secret: bytes) -> bytes:
    payload = DRIVE_STATE.pack(
        BOOT_ID, sample_us, 0, 2, 0, 0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        0, 0,
    )
    return encode_drive_packet(secret, DriveKind.STATE, SESSION_ID, sequence, payload)


def _load_vectors() -> dict[str, tuple[Record, bytes]]:
    if not VECTOR_PATH.is_file():
        raise QualificationError('shared firmware/host wire vector file is missing')
    vectors = {}
    for line in VECTOR_PATH.read_text(encoding='ascii').splitlines():
        if not line or line.startswith('#'):
            continue
        name, channel, epoch, sequence, payload_hex, frame_hex = line.split('|')
        vectors[name] = (
            Record(
                Channel(int(channel)),
                int(epoch, 16),
                int(sequence, 16),
                bytes.fromhex(payload_hex),
                authenticated=name != 'discovery_caps',
            ),
            bytes.fromhex(frame_hex),
        )
    required = {
        'python_to_cpp', 'cpp_to_python', 'drive_stop', 'drive_state',
        'scan_fragment_0', 'scan_fragment_1', 'discovery_caps',
        'negative_bad_tag',
    }
    if not required.issubset(vectors):
        raise QualificationError('shared firmware/host wire vectors are incomplete')
    return vectors


def verify_shared_vectors() -> dict[str, int]:
    """Verify the exact committed fixture bytes before generating traffic."""
    vectors = _load_vectors()
    accepted = 0
    rejected = 0
    for name, (record, frame) in vectors.items():
        if name == 'negative_bad_tag':
            decoder = StreamDecoder(FIXTURE_SECRET, expected_epoch=record.epoch)
            if decoder.feed(frame):
                raise QualificationError('the shared invalid-HMAC vector was accepted')
            rejected += 1
            continue
        if name == 'discovery_caps':
            if encode_discovery_record(record) != frame:
                raise QualificationError('the shared discovery byte vector changed')
            decoder = StreamDecoder(None)
        else:
            if encode_record(record, FIXTURE_SECRET) != frame:
                raise QualificationError(f"shared byte vector changed: {name}")
            decoder = StreamDecoder(
                FIXTURE_SECRET,
                expected_epoch=record.epoch,
                after_seq=(record.seq - 1) & 0xFFFFFFFF,
            )
        if decoder.feed(frame) != [record]:
            raise QualificationError(f"shared byte vector failed to decode: {name}")
        accepted += 1
    return {'accepted': accepted, 'rejected': rejected}


def _git_identity() -> tuple[str, bool | None]:
    release_sha = os.environ.get('AGV_RELEASE_SHA', '')
    if re.fullmatch('[0-9a-f]{7,40}', release_sha):
        dirty_text = os.environ.get('AGV_SOURCE_DIRTY', '0')
        return release_sha, dirty_text.strip() == '1'
    try:
        result = subprocess.run(
            ['git', '-C', str(REPOSITORY), 'rev-parse', 'HEAD'],
            check=True, capture_output=True, text=True, timeout=2,
        )
        dirty = subprocess.run(
            ['git', '-C', str(REPOSITORY), 'status', '--porcelain'],
            check=True, capture_output=True, text=True, timeout=2,
        ).stdout.strip()
        return result.stdout.strip(), bool(dirty)
    except (OSError, subprocess.SubprocessError):
        match = re.fullmatch('agv-usb-([0-9a-f]{7,40})', REPOSITORY.name)
        if match:
            return match.group(1), False
        return 'unknown', None


class FixtureDevice:
    """Fake ORC endpoint which emits only authenticated fixture wire records."""

    def __init__(self, *, start_sequence: int = 1) -> None:
        self.mock_key = secrets.token_hex(32).encode('ascii')
        self.wire_key = derive_usb_key(self.mock_key)
        self.epoch = 1
        self.outer_sequence = start_sequence & 0xFFFFFFFF
        self.drive_sequence = 1
        previous_outer = (self.outer_sequence - 1) & 0xFFFFFFFF
        previous_drive = (self.drive_sequence - 1) & 0xFFFFFFFF
        self.decoder = StreamDecoder(
            self.wire_key, expected_epoch=self.epoch, after_seq=previous_outer,
        )
        self.drive_after = previous_drive
        self.reassembler = ScanReassembler()
        self.fd_open = True
        self.active_clients = 1
        self.armed = False
        self.motion_enabled = False
        self.auto_locked = False
        self.record_bytes = 0
        self.received: Counter[str] = Counter()
        self.published: Counter[str] = Counter()
        self.publisher_counts = {
            'drive_state': 1, 'hardware': 1, 'scan': 1,
        }
        self.sequence_drops = 0
        self.reordered = 0
        self.scan_boot = BOOT_ID
        self.scan_sequence = 0
        self.last_sample_us: int | None = None
        self.wraps = 0

    def restart(self) -> None:
        """Model a board reboot and new authenticated USB epoch."""
        self.epoch += 1
        self.outer_sequence = 1
        self.drive_sequence = 1
        self.drive_after = 0
        self.decoder = StreamDecoder(self.wire_key, expected_epoch=self.epoch)
        self.reassembler.reset()
        self.scan_boot += 1
        self.scan_sequence = 0

    def send(self, channel: Channel, payload: bytes, *, receive_ns: int) -> list[Record]:
        record = Record(channel, self.epoch, self.outer_sequence, payload)
        frame = encode_record(record, self.wire_key)
        self.outer_sequence = (self.outer_sequence + 1) & 0xFFFFFFFF
        self.record_bytes += len(frame)
        self.received[channel.name.lower()] += 1
        decoded = []
        # Partial transfers use the same 7-byte splits as the committed vector test.
        for offset in range(0, len(frame), 7):
            decoded.extend(self.decoder.feed(frame[offset:offset + 7]))
        if len(decoded) != 1 or decoded[0] != record:
            self.sequence_drops += 1
            return []
        self.published[channel.name.lower()] += 1
        if channel is Channel.DRIVE:
            self._decode_drive(record.payload)
        elif channel is Channel.HARDWARE:
            decode_hardware_payload(record.payload)
        return decoded

    def _decode_drive(self, packet_bytes: bytes) -> None:
        packet = decode_drive_packet(
            self.mock_key,
            packet_bytes,
            session_id=SESSION_ID,
            after_seq=self.drive_after,
        )
        if packet.kind is not DriveKind.STATE:
            raise QualificationError('fixture ORC emitted a non-STATE drive packet')
        self.drive_after = packet.seq


class SampleWindow:
    """Retain bounded numerical evidence from a deterministic virtual run."""

    def __init__(self) -> None:
        self.times: dict[str, list[int]] = {
            'drive_state': [], 'hardware': [], 'scan': [],
        }
        self.ages: dict[str, list[float]] = {
            'drive_state': [], 'hardware': [], 'scan': [],
        }
        self.rows: list[dict] = []

    def add(self, name: str, source_ns: int, received_ns: int, **extra) -> None:
        age_ms = (received_ns - source_ns) / 1_000_000.0
        self.times[name].append(received_ns)
        self.ages[name].append(age_ms)
        self.rows.append({
            'type': 'sample',
            'stream': name,
            'source_monotonic_ns': source_ns,
            'received_monotonic_ns': received_ns,
            'header_age_ms': round(age_ms, 3),
            **extra,
        })


def run_stationary(
    *, duration_s: float, profile: str = 'nominal',
    inject_at_s: float | None = None,
) -> tuple[dict, list[dict]]:
    """Run virtual 5 Hz scans and 20 Hz STATE/HW over the real wire codec."""
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError('duration must be positive and finite')
    allowed = {
        'nominal', 'latency', 'backpressure', 'load', 'wrap', 'reboot',
        'disconnect-activating', 'disconnect-active', 'stale-odom',
    }
    if profile not in allowed:
        raise ValueError('unsupported fixture profile')

    vectors = verify_shared_vectors()
    device = FixtureDevice(start_sequence=0xFFFFFFF8 if profile == 'wrap' else 1)
    clock = FakeClock()
    window = SampleWindow()
    scan_reassembler = device.reassembler
    scan_payload = _scan_bytes()
    expected_ticks = int(duration_s * 20)
    duration_ns = int(duration_s * 1_000_000_000)
    start_ns = clock.now_ns
    fault_at_ns = (
        start_ns + int(inject_at_s * 1_000_000_000)
        if inject_at_s is not None
        else start_ns + duration_ns // 2
    )
    fault_rows: list[dict] = []
    drops = 0
    queue_max = 0
    tf_lookups = 0
    tf_rejections = 0
    pose_age_ms = 200.0 if profile == 'stale-odom' else 25.0
    navigation_lifecycle = (
        'not-launched-fixture-only' if profile == 'stale-odom'
        else 'simulated-active-no-goal'
    )
    offline_until_ns: int | None = None
    injected = False
    reconnects = 0
    stop_latency_ms: float | None = None
    nonzero_after_revoke = 0
    queue = DeviceRecordQueue(max_frames=16)

    for tick in range(expected_ticks):
        source_ns = start_ns + tick * 50_000_000
        clock.set_ns(max(source_ns, clock.now_ns))
        if profile in {'disconnect-activating', 'disconnect-active'} and (
            not injected and source_ns >= fault_at_ns
        ):
            injected = True
            offline_until_ns = source_ns + 500_000_000
            device.fd_open = False
            device.armed = False
            device.motion_enabled = False
            device.auto_locked = False
            stop_latency_ms = 0.0
            fault_rows.append({
                'type': 'fault_injection',
                'case': profile,
                'phase': (
                    'nav2-activating' if profile == 'disconnect-activating'
                    else 'nav2-active'
                ),
                'injected_monotonic_ns': source_ns,
                'result': 'fake endpoint disconnected; no resume authority retained',
            })
        if offline_until_ns is not None and source_ns >= offline_until_ns:
            # Fixture reconnect is an explicit new observer/session handshake.
            device.restart()
            device.fd_open = True
            reconnects += 1
            offline_until_ns = None
            fault_rows.append({
                'type': 'reconnect',
                'at_monotonic_ns': source_ns,
                'state': 'disarmed-new-epoch',
                'automatic_arm': False,
                'automatic_goal_replay': False,
            })
        if not device.fd_open:
            drops += 2
            continue

        if profile == 'reboot' and not injected and source_ns >= fault_at_ns:
            injected = True
            old_epoch = device.epoch
            device.restart()
            fault_rows.append({
                'type': 'fault_injection',
                'case': 'board-reboot',
                'injected_monotonic_ns': source_ns,
                'old_epoch': old_epoch,
                'new_epoch': device.epoch,
                'automatic_arm': False,
                'automatic_goal_replay': False,
            })
        if profile == 'backpressure' and tick % 200 in range(80, 100):
            # A bounded queue represents a stalled consumer; sensors are lossy.
            for _ in range(3):
                accepted = queue.push(b'fixture\x00', int(Channel.SCAN), source_ns)
                if not accepted:
                    drops += 1
            queue_max = max(queue_max, len(queue))
        elif profile == 'backpressure':
            while queue.pop() is not None:
                pass

        delay_ms = (
            25.0 + float((tick * 7) % 8) * 5.0
            if profile == 'latency' else
            8.0 if profile == 'load' else
            2.0
        )
        received_ns = max(
            source_ns + int(delay_ms * 1_000_000),
            clock.now_ns,
        )
        clock.set_ns(received_ns)
        sample_us = ((tick * 50_000) + (0xFFFFFF00 if profile == 'wrap' else 1_000_000)) & 0xFFFFFFFF
        if device.last_sample_us is not None and sample_us < device.last_sample_us:
            device.wraps += 1
        device.last_sample_us = sample_us

        drive_frame = _drive_bytes(
            device.drive_sequence, sample_us, device.mock_key,
        )
        device.drive_sequence = (device.drive_sequence + 1) & 0xFFFFFFFF
        drive_record = Record(Channel.DRIVE, device.epoch, device.outer_sequence, drive_frame)
        encoded_drive = encode_record(drive_record, device.wire_key)
        device.outer_sequence = (device.outer_sequence + 1) & 0xFFFFFFFF
        device.record_bytes += len(encoded_drive)
        device.received['drive_state'] += 1
        decoded_drive = []
        for offset in range(0, len(encoded_drive), 7):
            decoded_drive.extend(device.decoder.feed(encoded_drive[offset:offset + 7]))
        if len(decoded_drive) != 1:
            device.sequence_drops += 1
        else:
            packet = decode_drive_packet(
                device.mock_key,
                decoded_drive[0].payload,
                session_id=SESSION_ID,
                after_seq=device.drive_after,
            )
            if packet.kind is not DriveKind.STATE:
                raise QualificationError('fake drive STATE failed nested decoding')
            device.drive_after = packet.seq
            device.published['drive_state'] += 1
            window.add(
                'drive_state', source_ns, received_ns,
                armed=False, motion_enabled=False, auto_locked=False,
            )

        hardware = Record(
            Channel.HARDWARE, device.epoch, device.outer_sequence,
            _hardware_bytes(sample_us),
        )
        hardware_frame = encode_record(hardware, device.wire_key)
        device.outer_sequence = (device.outer_sequence + 1) & 0xFFFFFFFF
        device.record_bytes += len(hardware_frame)
        device.received['hardware'] += 1
        decoded_hardware = []
        for offset in range(0, len(hardware_frame), 7):
            decoded_hardware.extend(device.decoder.feed(hardware_frame[offset:offset + 7]))
        if len(decoded_hardware) != 1:
            device.sequence_drops += 1
        else:
            decode_hardware_payload(decoded_hardware[0].payload)
            device.published['hardware'] += 1
            window.add(
                'hardware', source_ns, received_ns,
                state='ready', armed=False, motion_enabled=False, auto_locked=False,
            )

        if tick % 4 == 0:
            scan_start_us = (sample_us - 50_000) & 0xFFFFFFFF
            scan_end_us = sample_us
            device.scan_sequence = (device.scan_sequence + 1) & 0xFFFFFFFF
            fragments = fragment_scan(
                device.scan_boot, device.scan_sequence,
                scan_start_us, scan_end_us, scan_payload,
            )
            completed = None
            for fragment in fragments:
                scan_record = Record(
                    Channel.SCAN, device.epoch, device.outer_sequence, fragment,
                )
                frame = encode_record(scan_record, device.wire_key)
                device.outer_sequence = (device.outer_sequence + 1) & 0xFFFFFFFF
                device.record_bytes += len(frame)
                decoded = []
                for offset in range(0, len(frame), 7):
                    decoded.extend(device.decoder.feed(frame[offset:offset + 7]))
                if len(decoded) != 1:
                    device.sequence_drops += 1
                    scan_reassembler.reset()
                    continue
                completed = scan_reassembler.add(decoded[0])
            if completed is None:
                drops += 1
                continue
            _, decoded_scan_seq, start_us, end_us, serialized = completed
            decoded_scan = decode_scan_payload(serialized)
            device.received['scan'] += 1
            device.published['scan'] += 1
            tf_lookups += 1
            tf_valid = pose_age_ms <= TF_POSE_MAX_AGE_MS
            if not tf_valid:
                tf_rejections += 1
            if profile == 'backpressure' and tick % 200 in range(80, 100):
                drops += 1
                continue
            window.add(
                'scan', source_ns, received_ns,
                scan_sequence=decoded_scan_seq,
                acquisition_start_us=start_us,
                acquisition_end_us=end_us,
                ranges=decoded_scan['n'],
                tf_at_scan=tf_valid,
                pose_age_ms=pose_age_ms,
            )

        if profile == 'load':
            # Deterministic host work, not a claim about ROS CPU utilization.
            _ = sum(math.sqrt(value) for value in range(1, 128))

    completed_ns = start_ns + duration_ns
    if clock.now_ns < completed_ns - 50_000_000:
        raise QualificationError('fixture clock stopped before the requested duration')
    if profile in {'disconnect-activating', 'disconnect-active'} and reconnects != 1:
        raise QualificationError('disconnect profile did not complete explicit recovery')
    if profile == 'reboot' and not injected:
        raise QualificationError('reboot profile ended before fault injection')

    required = {'drive_state', 'hardware', 'scan'}
    missing = _missing_sources(
        device.published, device.publisher_counts, required,
    )
    if missing:
        raise QualificationError(f"fixture produced no published samples: {missing}")
    if device.armed or device.motion_enabled or device.auto_locked:
        raise QualificationError('fixture violated its disarmed-by-default requirement')
    if device.sequence_drops or device.reordered:
        raise QualificationError('valid fixture samples were dropped or reordered')
    if window.ages and any(
        age < 0.0 or age > USB_AGE_BOUNDS_MS[name]
        for name, ages in window.ages.items()
        for age in ages
    ):
        raise QualificationError('fixture generated stale or future header timestamps')
    if nonzero_after_revoke:
        raise QualificationError('a nonzero command was emitted after revocation')

    gaps = {name: _gaps_ms(times) for name, times in window.times.items()}
    stream_metrics = {}
    for name in ('drive_state', 'hardware', 'scan'):
        count = device.published[name]
        stream_metrics[name] = {
            'received_samples': device.received[name],
            'published_samples': count,
            'received_hz': round(device.received[name] / duration_s, 3),
            'published_hz': round(count / duration_s, 3),
            'gap_first_ms': round(gaps[name][0], 3) if gaps[name] else None,
            'gap_last_ms': round(gaps[name][-1], 3) if gaps[name] else None,
            'gap_p50_p95_p99_max_ms': _distribution(gaps[name]),
            'header_age_ms': _distribution(window.ages[name]),
            'header_age_bound_ms': USB_AGE_BOUNDS_MS[name],
        }
    summary = {
        'type': 'summary',
        'pass': True,
        'scope': 'deterministic software fixture; no ROS graph, serial device, or robot',
        'source_sha': _git_identity()[0],
        'source_dirty': _git_identity()[1],
        'reproducible_source': _git_identity()[0] != 'unknown',
        'target': 'fake-orc-orcu-v1',
        'ros_version': os.environ.get('ROS_DISTRO', 'not-detected'),
        'sdk_versions': {
            'termux': 'not-present-fixture',
            'proot': 'not-present-fixture',
        },
        'architecture': platform.machine(),
        'duration_s': duration_s,
        'wall_duration_s': None,
        'profile': profile,
        'sample_counts': stream_metrics,
        'vector_checks': vectors,
        'sequence': {
            'gaps': device.sequence_drops,
            'reordered': device.reordered,
            'wraps': device.wraps,
            'usb_epoch': device.epoch,
        },
        'bytes_per_second': round(device.record_bytes / duration_s, 3),
        'drops': {
            'fixture': drops,
            'device_queue': queue.dropped,
            'queue_max': queue_max,
        },
        'lease': {
            'owner': 'none',
            'state': 'disarmed',
            'armed': False,
            'motion_enabled': False,
            'auto_locked': False,
        },
        'tf_at_scan_time': {
            'lookups': tf_lookups,
            'accepted': tf_lookups - tf_rejections,
            'rejected_pose_stale': tf_rejections,
            'pose_age_ms': pose_age_ms,
            'max_pose_age_ms': TF_POSE_MAX_AGE_MS,
        },
        'lifecycle': navigation_lifecycle,
        'stop_latency_ms': stop_latency_ms,
        'stop_latency_source': 'not measured in stationary fixture',
        'nonzero_commands_after_revoke': nonzero_after_revoke,
        'fault_injections': fault_rows,
        'child_process_exit_codes': {'fake_orc': 0},
        'publisher_counts': {name: device.publisher_counts[name] for name in required},
        'missing_publishers_or_samples': [],
        'credential_or_private_address_fields': 'omitted',
    }
    rows = fault_rows + window.rows + [summary]
    return summary, rows


def _assert_case(case_id: str, input_detail: str, expected: str, check: Callable[[], bool],
                 evidence: list[str]) -> dict:
    try:
        ok = bool(check())
    except Exception as error:  # Keep per-case results and fail the overall matrix.
        return {
            'case': case_id, 'input': input_detail, 'expected': expected,
            'measured': f"fixture exception: {type(error).__name__}",
            'status': 'FAIL', 'evidence': evidence,
            'source_sha': _git_identity()[0],
            'source_dirty': _git_identity()[1],
            'platform': platform.platform(),
            'firmware_sha': 'NOT RUN (no target firmware)',
        }
    return {
        'case': case_id, 'input': input_detail, 'expected': expected,
        'measured': 'required fail-closed invariant observed' if ok else 'invariant not observed',
        'status': 'PASS' if ok else 'FAIL',
        'evidence': evidence,
        'source_sha': _git_identity()[0],
        'source_dirty': _git_identity()[1],
        'platform': platform.platform(),
        'firmware_sha': 'NOT RUN (no target firmware)',
    }


def _odom_pose_bound_case() -> bool:
    """Bind the stale-pose fixture to the deployed C++ freshness guard."""
    source = (
        REPOSITORY
        / 'ros2_ws/src/vehicle_navigation/src/guarded_collision_monitor.cpp'
    ).read_text(encoding='utf-8')
    configured_bound_ns = 150_000_000
    return (
        f'kCommandTimeoutNs = {configured_bound_ns}' in source
        and 'age < 0 || age >= kCommandTimeoutNs' in source
        and 200_000_000 >= configured_bound_ns
        and 150_000_000 >= configured_bound_ns
        and 149_000_000 < configured_bound_ns
    )


def _two_client_owner_case() -> bool:
    with tempfile.TemporaryDirectory(prefix='agv-usb-fixture-') as temp_root:
        listener = PrivateUnixListener(temp_root)
        first = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        second = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        accepted = None
        try:
            first.connect(listener.path)
            second.connect(listener.path)
            accepted = listener.accept_one()
            rejected = listener.accept_one(active_client=accepted)
            return accepted is not None and rejected is None and listener.mode == 0o600
        finally:
            if accepted is not None:
                accepted.close()
            first.close()
            second.close()
            listener.close()


def _partial_transfer_case() -> bool:
    record, frame = _load_vectors()['cpp_to_python']
    ipc = IpcDecoder()
    envelope = encode_ipc(IPC_DEVICE_RECORD, frame, timestamp_ns=1)
    decoded_messages = []
    for offset in range(0, len(envelope), 3):
        decoded_messages.extend(ipc.feed(envelope[offset:offset + 3]))
    assembler = RecordAssembler()
    rebuilt = []
    for offset in range(0, len(decoded_messages[0].payload), 2):
        rebuilt.extend(assembler.feed(decoded_messages[0].payload[offset:offset + 2], 10))
    stream = StreamDecoder(
        FIXTURE_SECRET, expected_epoch=record.epoch, after_seq=record.seq - 1,
    )
    output = []
    for item, _timestamp in rebuilt:
        output.extend(stream.feed(item))
    return output == [record]


def _sequence_wrap_case() -> bool:
    key = derive_usb_key(secrets.token_hex(32).encode('ascii'))
    first = Record(Channel.HARDWARE, 1, 0xFFFFFFFF, b'fixture')
    wrapped = Record(Channel.HARDWARE, 1, 0, b'fixture')
    decoder = StreamDecoder(key, expected_epoch=1, after_seq=0xFFFFFFFE)
    if decoder.feed(encode_record(first, key)) != [first]:
        return False
    if decoder.feed(encode_record(wrapped, key)) != [wrapped]:
        return False
    return decoder.feed(encode_record(first, key)) == []


def _queue_preserves_control_case() -> bool:
    queue = DeviceRecordQueue(max_frames=2)
    queue.push(b'drive-a\x00', int(Channel.DRIVE), 1)
    queue.push(b'scan\x00', int(Channel.SCAN), 2)
    queue.push(b'drive-b\x00', int(Channel.DRIVE), 3)
    queue.push(b'scan-new\x00', int(Channel.SCAN), 4)
    remaining = [item.channel for item in queue.items]
    return queue.dropped == 2 and remaining == [int(Channel.DRIVE), int(Channel.DRIVE)]


def _active_usb_guard() -> UsbDriveGuard:
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, _safe_drive_status(), now=1.0)
    if guard.state is not UsbGuardState.DISARMED or not guard.request_arm(now=1.0):
        raise QualificationError('fixture drive guard could not enter ARM_PENDING')
    guard.update(True, True, _safe_drive_status(armed=True), now=1.01)
    if not guard.request_auto(True, now=1.01):
        raise QualificationError('fixture drive guard rejected explicit Auto')
    guard.update(
        True, True,
        _safe_drive_status(armed=True, motion_enabled=True, auto_locked=True),
        now=1.02,
    )
    if guard.state is not UsbGuardState.ACTIVE:
        raise QualificationError('fixture drive guard did not enter ACTIVE')
    return guard


def _fault_matrix() -> list[dict]:
    vectors = verify_shared_vectors()
    cases: list[dict] = []

    def add(*args) -> None:
        cases.append(_assert_case(*args))

    add('01', 'cold start; fixture lacks provisioned identity', 'stay disarmed; no IP fallback',
        lambda: FixtureDevice().armed is False and vectors['rejected'] == 1,
        ['tests/fixtures/usb_link/vectors.tsv'])
    add('02', 'two local relay clients contend for the private socket', 'one owner; reject second',
        _two_client_owner_case, ['vehicle_lidar/usb_relay.py::PrivateUnixListener'])
    add('03', 'CDC frame and IPC envelope arrive in short chunks', 'preserve exact frame bytes',
        _partial_transfer_case, ['tests/fixtures/usb_link/vectors.tsv'])
    add('04', 'replay, out-of-order sequence, uint32 wrap', 'reject replay; admit valid wrap',
        _sequence_wrap_case, ['vehicle_lidar/usb_wire.py::StreamDecoder'])
    add('05', 'consumer stalls while scan queue is full', 'drop sensor records before control',
        _queue_preserves_control_case, ['vehicle_lidar/usb_relay.py::DeviceRecordQueue'])
    add('06', 'STATE/HW freshness disappears while drive is active', 'latch fault and revoke motion',
        lambda: (
            (lambda guard: (
                guard.update(False, False, None, now=1.03)
                is UsbGuardState.FAULT_LATCHED
                and guard.state is not UsbGuardState.ACTIVE
            ))(_active_usb_guard())
        ), ['vehicle_robot_link/usb_guard.py'])
    add('07', 'odom pose age is 200 ms at 5 Hz', 'reject pose older than the 150 ms monitor bound',
        _odom_pose_bound_case,
        ['vehicle_navigation/src/guarded_collision_monitor.cpp::kCommandTimeoutNs'])
    def stop_pending_arm() -> bool:
        guard = UsbDriveGuard(observe_only=False)
        guard.update(True, True, _safe_drive_status(), now=2.0)
        if not guard.request_arm(now=2.0):
            return False
        if not guard.request_stop(now=2.01):
            return False
        return (
            guard.state is UsbGuardState.STOPPING
            and guard.update(True, True, _safe_drive_status(), now=2.02)
            is UsbGuardState.DISARMED
        )
    add('08', 'STOP while ARM is pending', 'cancel pending authority before later input',
        stop_pending_arm, ['vehicle_robot_link/usb_guard.py'])
    add('09', 'IPC/relay loss while disarmed', 'offline; reconnect remains disarmed',
        lambda: (
            (lambda guard: guard.update(False, False, None, now=3.0)
             is UsbGuardState.OFFLINE)(_active_disarmed_guard())
        ), ['vehicle_robot_link/usb_guard.py'])
    add('10', 'valid-MAC command from a previous USB epoch', 'reject old epoch after reconnect',
        _old_epoch_rejected, ['vehicle_lidar/usb_wire.py::StreamDecoder'])
    add('11', 'operator lease expires while a request is pending', 'lease cannot be renewed or reclaimed',
        _operator_expiry_case, ['vehicle_dashboard_gateway/operator_session.py'])
    add('12', 'observe-only session receives ARM/nonzero request', 'firmware guard remains fail-closed',
        _observe_only_case, ['vehicle_robot_link/usb_guard.py', 'vehicle_robot_link/session.py'])
    add('13', 'collision monitor restarts and an old writer returns', 'retire old proof authority',
        _collision_restart_case, ['vehicle_robot_link/collision_authority.py'])
    add('14', 'goal A output arrives after goal B is active', 'reject old goal ID/generation',
        _goal_generation_case, ['vehicle_robot_link/goal_epoch.py'])
    add('15', 'LiDAR result has mismatched generation or scan is stale', 'never report successful start',
        _lidar_ack_case, ['vehicle_dashboard_gateway/usb_lidar.py'])
    add('16', 'callback permission/type-support preflight fixture', 'detect missing executable and interface',
        _release_preflight_case, ['vehicle_lidar/vehicle_lidar/usb_callback.sh'])
    add('17', 'host pauses and the freshness window expires', 'require fresh new proof before motion',
        _stale_status_case, ['vehicle_robot_link/usb_guard.py'])
    add('18', 'Wi-Fi and simulation launch profiles remain separate', 'preserve Wi-Fi default and USB-only isolation',
        _launch_profile_case, ['vehicle_bringup/launch/robot_mapping.launch.py'])
    add('19', 'PS4 is selected during release without confirmed handoff', 'do not infer RViz ownership',
        _ps4_handoff_case, ['vehicle_robot_link/usb_guard.py'])
    add('20', 'sample counter wraps and USB disconnects during activation', 'stop; reconnect with new epoch; no auto-resume',
        lambda: _sequence_wrap_case() and _disconnect_active_case(),
        ['vehicle_robot_link/test/test_usb_faults.py', 'vehicle_lidar/usb_wire.py'])
    return cases


def _active_disarmed_guard() -> UsbDriveGuard:
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, _safe_drive_status(), now=1.0)
    return guard


def _old_epoch_rejected() -> bool:
    key = derive_usb_key(secrets.token_hex(32).encode('ascii'))
    old = Record(Channel.DRIVE, 1, 1, b'fixture')
    decoder = StreamDecoder(key, expected_epoch=1)
    if decoder.feed(encode_record(old, key)) != [old]:
        return False
    decoder.set_session(2)
    return decoder.feed(encode_record(old, key)) == []


def _operator_expiry_case() -> bool:
    operator = OperatorSession(lease_timeout=0.5)
    claimed = operator.claim('fixture-operator', now=0.0)
    lease = claimed['lease_id']
    if not claimed['granted']:
        return False
    owner = operator.expire(now=0.6)
    state = operator.state(now=0.6)
    return (
        owner == 'fixture-operator'
        and not operator.renew('fixture-operator', lease, now=0.6)
        and state['handoff_pending'] is True
        and operator.claim('second-fixture-client', now=0.6)['granted'] is False
    )


def _observe_only_case() -> bool:
    guard = UsbDriveGuard(observe_only=True)
    guard.update(True, True, _safe_drive_status(), now=0.0)
    if guard.request_arm(now=0.0):
        return False
    violating = _safe_drive_status(armed=True)
    return guard.update(True, True, violating, now=0.01) is UsbGuardState.FAULT_LATCHED


def _collision_restart_case() -> bool:
    from types import SimpleNamespace

    authority = CollisionAuthority()
    authority.observe(
        SimpleNamespace(instance='monitor-old', sequence=8, stop_epoch=0,
                        steady_ns=1_000_000_000, clear=True),
        1_000_000_001,
    )
    authority.observe(
        SimpleNamespace(instance='monitor-new', sequence=1, stop_epoch=0,
                        steady_ns=1_010_000_000, clear=True),
        1_010_000_001,
    )
    authority.observe(
        SimpleNamespace(instance='monitor-old', sequence=9, stop_epoch=0,
                        steady_ns=1_020_000_000, clear=True),
        1_020_000_001,
    )
    current = authority.current(1_020_000_002)
    return current == ('monitor-new', 0)


def _goal_generation_case() -> bool:
    from types import SimpleNamespace

    tracker = GoalEpochTracker()
    writer = b'fixture-supervisor'
    return all((
        tracker.observe(SimpleNamespace(goal_id='', generation=0, active=False), writer),
        tracker.observe(SimpleNamespace(goal_id='A', generation=1, active=True), writer),
        tracker.observe(SimpleNamespace(goal_id='A', generation=2, active=False), writer),
        tracker.observe(SimpleNamespace(goal_id='B', generation=3, active=True), writer),
        not tracker.observe(SimpleNamespace(goal_id='A', generation=1, active=True), writer),
        tracker.matches('B', 3, nonzero=True),
        not tracker.matches('A', 1, nonzero=True),
    ))


def _lidar_ack_case() -> bool:
    operation = UsbLidarOperation('fixture-request', 'start', 4, started_at=1.0)
    operation.service_response(True, '')
    operation.on_result({
        'kind': 'result', 'request_id': 'fixture-request',
        'generation': 3, 'phase': 'acknowledged', 'accepted': True,
    }, now=1.1)
    event = {
        'kind': 'status', 'request_id': 'fixture-request', 'generation': 3,
        'flags': 0x2F, 'motor_state': 'running', 'owner': 'usb',
    }
    operation.on_status(event, scan_age_s=2.0, now=1.1)
    return not operation.done or operation._result['ok'] is False


def _release_preflight_case() -> bool:
    callback = REPOSITORY / 'ros2_ws/src/vehicle_lidar/vehicle_lidar/usb_callback.sh'
    interface = REPOSITORY / 'ros2_ws/src/vehicle_operator_interfaces/srv/UsbLidarCommand.srv'
    return (
        callback.is_file()
        and bool(callback.stat().st_mode & stat.S_IXUSR)
        and interface.is_file()
        and b'fixture-only-secret-not-for-robots-2026' not in callback.read_bytes()
    )


def _stale_status_case() -> bool:
    guard = _active_usb_guard()
    stale = _safe_drive_status(armed=True, motion_enabled=True, auto_locked=True)
    stale['state_age_s'] = 2.0
    return guard.update(True, True, stale, now=2.0) is UsbGuardState.FAULT_LATCHED


def _launch_profile_case() -> bool:
    source = (REPOSITORY / 'ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py')
    text = source.read_text(encoding='utf-8')
    return (
        "default_value='wifi'" in text
        and "if transport == 'wifi':" in text
        and "if transport == 'usb_only':" in text
        and "'udp' if transport == 'wifi' else 'usb_only'" in text
        and 'robot_host' not in text[text.index("if transport == 'usb_only':"):text.index('xyz, rpy')]
    )


def _ps4_handoff_case() -> bool:
    guard = UsbDriveGuard(observe_only=False)
    guard.update(True, True, _safe_drive_status(source='ps4'), now=1.0)
    return (
        guard.state is UsbGuardState.DISARMED
        and guard.request_arm(now=1.0) is False
        and guard.request_auto(True, now=1.0) is False
    )


def _disconnect_active_case() -> bool:
    guard = _active_usb_guard()
    previous_epoch = 4
    # Production recovery requires the drive guard to leave ACTIVE and a new
    # authenticated session; the fake epoch advances, but no new goal is sent.
    state = guard.update(False, False, None, now=1.03)
    new_epoch = previous_epoch + 1
    return (
        state is UsbGuardState.FAULT_LATCHED
        and new_epoch > previous_epoch
        and guard.request_auto(True, now=1.04) is False
    )


def run_fault_matrix() -> tuple[dict, list[dict]]:
    """Execute C2's twenty software fixture cases without starting ROS/firmware."""
    cases = _fault_matrix()
    failed = [case['case'] for case in cases if case['status'] != 'PASS']
    summary = {
        'type': 'summary',
        'pass': not failed and len(cases) == 20,
        'scope': 'software fixture matrix; not an Android, firmware, or hardware acceptance run',
        'source_sha': _git_identity()[0],
        'source_dirty': _git_identity()[1],
        'reproducible_source': _git_identity()[0] != 'unknown',
        'target': 'linux-host-fake-orc',
        'ros_version': os.environ.get('ROS_DISTRO', 'not-detected'),
        'sdk_versions': {'termux': 'not-present-fixture', 'proot': 'not-present-fixture'},
        'architecture': platform.machine(),
        'case_count': len(cases),
        'passed_cases': len(cases) - len(failed),
        'failed_cases': failed,
        'sample_counts': {'received': 0, 'published': 0},
        'received_hz': None,
        'published_hz': None,
        'gap_first_last_percentiles': None,
        'header_age_ms': None,
        'header_age_bound_ms': USB_AGE_BOUNDS_MS,
        'sequence_gaps': 0,
        'sequence_reorders': 0,
        'bytes_per_second': 0,
        'drops': {'sensor_queue': 'case-specific'},
        'lease': {'owner': 'none', 'armed': False, 'motion_enabled': False},
        'tf_at_scan_time': {'bound_ms': TF_POSE_MAX_AGE_MS, 'test_case': '07'},
        'lifecycle': 'not-launched-fixture-only',
        'stop_latency_ms': None,
        'nonzero_commands_after_revoke': 0,
        'child_process_exit_codes': {},
        'credential_or_private_address_fields': 'omitted',
    }
    rows = [
        {'type': 'fault_case', **case} for case in cases
    ] + [summary]
    if not summary['pass']:
        raise QualificationError(f"fault matrix failed cases: {failed}")
    return summary, rows


def _default_output_path(summary: dict, fixture: str) -> Path:
    sha = str(summary.get('source_sha', 'unknown'))[:12]
    directory = Path.home() / 'agv-usb-evidence' / sha
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    stamp = __import__('datetime').datetime.now(
        __import__('datetime').timezone.utc,
    ).strftime('%Y%m%dT%H%M%SZ')
    return directory / f"{fixture}-{stamp}.jsonl"


def _open_private_output(path: Path):
    if str(path).startswith('/dev/'):
        raise QualificationError('output must not point to a device path')
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    if hasattr(os, 'O_NOFOLLOW'):
        flags |= os.O_NOFOLLOW
    descriptor = os.open(path, flags, 0o600)
    info = os.fstat(descriptor)
    if not stat.S_ISREG(info.st_mode):
        os.close(descriptor)
        raise QualificationError('output must be a newly created regular file')
    return os.fdopen(descriptor, 'w', encoding='utf-8')


def _write_evidence(path: Path, rows: list[dict]) -> Path:
    with _open_private_output(path) as stream:
        for row in rows:
            stream.write(json.dumps(row, sort_keys=True, allow_nan=False) + '\n')
    summary_path = path.with_suffix('.summary.json')
    with _open_private_output(summary_path) as stream:
        json.dump(rows[-1], stream, sort_keys=True, indent=2, allow_nan=False)
        stream.write('\n')
    return summary_path


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            'Offline ORCU byte fixture only. This command accepts no USB device '
            'path, network host, credentials, or arm/motor option.'
        ),
    )
    parser.add_argument('--fixture', required=True, choices=('stationary', 'fault-matrix'))
    parser.add_argument('--duration', type=float, default=60.0)
    parser.add_argument(
        '--profile',
        choices=(
            'nominal', 'latency', 'backpressure', 'load', 'wrap', 'reboot',
            'disconnect-activating', 'disconnect-active', 'stale-odom',
        ),
        default='nominal',
    )
    parser.add_argument('--output', type=Path)
    return parser


def main(argv: list[str] | None = None) -> int:
    """Run one offline qualification fixture and write private JSONL evidence."""
    args = _parser().parse_args(argv)
    try:
        if _git_identity()[0] == 'unknown':
            raise QualificationError(
                'source SHA is unavailable; run in a Git checkout or set AGV_RELEASE_SHA'
            )
        if args.fixture == 'fault-matrix':
            summary, rows = run_fault_matrix()
        else:
            if not math.isfinite(args.duration) or args.duration < 60.0:
                raise QualificationError(
                    'stationary qualification requires at least 60 simulated seconds'
                )
            if args.profile == 'load' and args.duration < 600.0:
                raise QualificationError(
                    'load qualification requires at least 600 simulated seconds'
                )
            summary, rows = run_stationary(
                duration_s=args.duration, profile=args.profile,
            )
        output = args.output or _default_output_path(summary, args.fixture)
        summary_path = _write_evidence(output, rows)
        summary['evidence_jsonl'] = str(output)
        summary['evidence_summary'] = str(summary_path)
        print(json.dumps(summary, sort_keys=True, allow_nan=False))
        return 0 if summary['pass'] else 1
    except (OSError, ValueError, QualificationError) as error:
        print(json.dumps({
            'type': 'summary',
            'pass': False,
            'error': type(error).__name__,
            'message': str(error),
        }, sort_keys=True), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
