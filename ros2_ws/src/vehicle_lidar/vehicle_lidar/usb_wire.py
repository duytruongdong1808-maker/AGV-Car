"""Bounded authenticated records for the ORC Full USB byte stream."""

from dataclasses import dataclass
from enum import IntEnum
import hmac
import math
from struct import Struct


MAGIC = b"ORCU"
VERSION = 1
HEADER = Struct("<4sBBBBIIH")
HEADER_SIZE = HEADER.size
TAG_SIZE = 32
MAX_PAYLOAD = 512
MAX_RAW_RECORD = HEADER_SIZE + MAX_PAYLOAD + TAG_SIZE
MAX_ENCODED_FRAME = MAX_RAW_RECORD + MAX_RAW_RECORD // 254 + 2
MAX_SCAN_SIZE = 4096
SCAN_FRAGMENT_HEADER = Struct("<IIIIHH")
BOOT_CAPS = Struct("<HBBI16sII")
UNPROVISIONED_BUILD_ID = b"unprovisioned\x00\x00\x00"
MAX_SCAN_FRAGMENT_DATA = MAX_PAYLOAD - SCAN_FRAGMENT_HEADER.size
MAX_SCAN_FRAGMENTS = (MAX_SCAN_SIZE + MAX_SCAN_FRAGMENT_DATA - 1) // MAX_SCAN_FRAGMENT_DATA
HARDWARE = Struct("<BBHIHHBBhhhhffffffB")
SCAN_METRICS = Struct("<BI7HI")
LIDAR_REQUEST = Struct("<QIBH")
LIDAR_RESULT = Struct("<QIBBH")
LIDAR_STATUS = Struct("<QIBBHHHIH")
SCAN_PAYLOAD_SIZE = SCAN_METRICS.size + 720 * 2
_U32_MASK = 0xFFFFFFFF
_SEQUENCE_HALF_RANGE = 0x80000000
HOST_FLAG_OBSERVE_ONLY = 1 << 0
KNOWN_FLAGS = HOST_FLAG_OBSERVE_ONLY


class Channel(IntEnum):
    """Version 1 record channel IDs."""

    BOOT_CAPS = 1
    DRIVE = 2
    SCAN = 3
    HARDWARE = 4
    LIDAR_REQUEST = 5
    LIDAR_RESULT = 6
    LIDAR_STATUS = 7
    LIDAR_HEARTBEAT = 8


LIDAR_RESULT_PHASES = {1: "received", 2: "queued", 3: "acknowledged"}
LIDAR_OWNERS = {0: "none", 1: "ps4", 2: "usb", 3: "wifi"}
LIDAR_MOTOR_STATES = {0: "stopped", 1: "starting", 2: "running", 3: "fault"}
LIDAR_STATUS_FLAGS = {
    "connected": 1 << 0,
    "hardware_ready": 1 << 1,
    "streaming": 1 << 2,
    "pwm_ready": 1 << 3,
    "pwm_fault": 1 << 4,
    "feedback_fresh": 1 << 5,
}


def encode_lidar_request(request_id: int, generation: int, action: str) -> bytes:
    """Encode the fixed firmware LIDAR_REQUEST record payload."""
    if type(request_id) is not int or not 0 < request_id <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError("LiDAR request ID must be a nonzero uint64")
    if type(generation) is not int or not 0 <= generation <= 0xFFFFFFFF:
        raise ValueError("LiDAR generation must be a uint32")
    if action == "start":
        action_code, target_millihz = 1, 5500
    elif action == "stop":
        action_code, target_millihz = 2, 0
    else:
        raise ValueError("LiDAR action must be start or stop")
    return LIDAR_REQUEST.pack(request_id, generation, action_code, target_millihz)


def decode_lidar_result(payload: bytes) -> dict:
    """Decode one fixed firmware result; reject unknown enum values."""
    if not isinstance(payload, bytes) or len(payload) != LIDAR_RESULT.size:
        raise ValueError("LiDAR result payload must be exactly 16 bytes")
    request_id, generation, phase, accepted, reason_code = LIDAR_RESULT.unpack(payload)
    if not request_id or phase not in LIDAR_RESULT_PHASES or accepted not in (0, 1):
        raise ValueError("LiDAR result contains an unsupported value")
    if reason_code > 13:
        raise ValueError("LiDAR result reason code is unsupported")
    return {
        "request_id": request_id,
        "generation": generation,
        "phase": LIDAR_RESULT_PHASES[phase],
        "accepted": accepted == 0,
        "reason_code": reason_code,
    }


def decode_lidar_status(payload: bytes) -> dict:
    """Decode one fixed firmware LiDAR status sample."""
    if not isinstance(payload, bytes) or len(payload) != LIDAR_STATUS.size:
        raise ValueError("LiDAR status payload must be exactly 26 bytes")
    (
        request_id, generation, owner, motor_state, flags, target_millihz,
        speed_millihz, sample_us, reason_code,
    ) = LIDAR_STATUS.unpack(payload)
    if owner not in LIDAR_OWNERS or motor_state not in LIDAR_MOTOR_STATES:
        raise ValueError("LiDAR status owner or motor state is unsupported")
    if flags & ~0x3F or reason_code > 13:
        raise ValueError("LiDAR status flags or reason code are unsupported")
    return {
        "request_id": request_id,
        "generation": generation,
        "owner": LIDAR_OWNERS[owner],
        "motor_state": LIDAR_MOTOR_STATES[motor_state],
        "flags": flags,
        "target_millihz": target_millihz,
        "speed_millihz": speed_millihz,
        "sample_us": sample_us,
        "reason_code": reason_code,
    }


HARDWARE_STATE_NAMES = (
    "diagnostic", "calibration-locked", "ready", "driving", "fault/disconnected",
)
HARDWARE_FAULT_NAMES = (
    "none", "calibration", "motor-driver", "command-source-unavailable",
    "imu-unavailable", "odometry-degraded", "heartbeat-expired",
    "loop-watchdog-unavailable", "control-deadline-missed",
)
HARDWARE_STOP_REASONS = (
    "none/driving", "no-ps4-command", "ps4-command-timeout",
    "command-source-disconnected", "calibration-required", "diagnostic-mode",
    "motor-driver-io-failure", "control-deadline-missed", "invalid-motor-command",
    "rear-wheel-stall-release-command-to-reset", "rear-encoder-feedback-lost",
    "invalid-rear-wheel-pid-config",
)
HARDWARE_FLAGS = {
    "snapshot_stale": 1 << 0,
    "control_deadline_ok": 1 << 1,
    "drive_calibration_ready": 1 << 2,
    "odometry_calibration_ready": 1 << 3,
    "motor_driver_ready": 1 << 4,
    "motor_driver_io_ok": 1 << 5,
    "ps4_receiver_ready": 1 << 6,
    "ps4_connected": 1 << 7,
    "imu_ready": 1 << 8,
    "heartbeat_alive": 1 << 9,
    "control_watchdog_ready": 1 << 10,
    "ps4_active": 1 << 11,
    "odometry_valid": 1 << 12,
    "armed": 1 << 13,
    "motion_enabled": 1 << 14,
    "auto_locked": 1 << 15,
}


@dataclass(frozen=True)
class Record:
    """A decoded record before its consumer applies channel semantics."""

    channel: Channel
    epoch: int
    seq: int
    payload: bytes
    authenticated: bool = True
    flags: int = 0

    def __post_init__(self) -> None:
        object.__setattr__(self, "channel", Channel(self.channel))
        if not isinstance(self.payload, bytes):
            raise TypeError("payload must be bytes")
        if type(self.flags) is not int or not 0 <= self.flags <= 0xFF:
            raise ValueError("record flags must be a uint8")
        if self.flags & ~KNOWN_FLAGS:
            raise ValueError("record contains unknown flags")
        if self.authenticated:
            if not 0 < self.epoch <= _U32_MASK:
                raise ValueError("authenticated epoch must be a nonzero uint32")
        elif (
            self.channel != Channel.BOOT_CAPS
            or self.epoch != 0
            or self.seq != 0
            or len(self.payload) != 32
            or self.flags != 0
        ):
            raise ValueError("only the fixed BOOT_CAPS discovery record may be unsigned")
        elif not _valid_discovery_payload(self.payload):
            raise ValueError("unsigned BOOT_CAPS may contain only fixed discovery fields")
        if not 0 <= self.seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError("payload exceeds 512-byte maximum")


def decode_hardware_payload(payload: bytes) -> dict:
    """Decode the fixed 47-byte firmware hardware snapshot schema v2."""
    if not isinstance(payload, bytes) or len(payload) != HARDWARE.size:
        raise ValueError("hardware payload must be exactly 47 bytes")
    (
        version, state, flags, captured_us, lease_age_ms, battery_mv, fault, source,
        duty_0, duty_1, duty_2, duty_3, command_vx, command_vy, command_wz,
        odom_vx, odom_vy, odom_wz, stop_reason,
    ) = HARDWARE.unpack(payload)
    if version != 2 or state >= len(HARDWARE_STATE_NAMES):
        raise ValueError("hardware payload version or state is unsupported")
    if (fault >= len(HARDWARE_FAULT_NAMES) or source not in (0, 1, 2)
            or stop_reason >= len(HARDWARE_STOP_REASONS)):
        raise ValueError("hardware payload fault, source or stop reason is unsupported")
    velocities = (command_vx, command_vy, command_wz, odom_vx, odom_vy, odom_wz)
    if not all(math.isfinite(value) for value in velocities):
        raise ValueError("hardware payload contains a non-finite velocity")
    return {
        "state": HARDWARE_STATE_NAMES[state],
        "fault": HARDWARE_FAULT_NAMES[fault],
        "stop_reason": HARDWARE_STOP_REASONS[stop_reason],
        "flags": flags,
        "captured_us": captured_us,
        "lease_age_ms": lease_age_ms,
        "battery_v": battery_mv / 1000.0,
        "source": ("rviz", "ps4", "unavailable")[source],
        "motor_duty": [duty / 1000.0 for duty in (duty_0, duty_1, duty_2, duty_3)],
        "command": {"vx": command_vx, "vy": command_vy, "wz": command_wz},
        "odometry": {"vx": odom_vx, "vy": odom_vy, "wz": odom_wz},
        "bits": {name: bool(flags & mask) for name, mask in HARDWARE_FLAGS.items()},
    }


def decode_scan_payload(payload: bytes) -> dict:
    """Decode firmware's fixed LDS02RR scan serialization into legacy fields."""
    if not isinstance(payload, bytes) or len(payload) != SCAN_PAYLOAD_SIZE:
        raise ValueError("serialized scan must be exactly 1463 bytes")
    (
        version, scan_time_us, valid_points, invalid_points, missing_points,
        packet_count, missing_packets, duplicate_packets, out_of_order_packets,
        checksum_errors,
    ) = SCAN_METRICS.unpack_from(payload)
    if version != 1 or scan_time_us <= 0:
        raise ValueError("serialized scan version or duration is invalid")
    offset = SCAN_METRICS.size
    ranges = list(Struct("<360H").unpack_from(payload, offset))
    offset += 720
    quality = list(Struct("<360H").unpack_from(payload, offset))
    if valid_points != sum(value > 0 for value in ranges):
        raise ValueError("serialized scan valid-point count does not match ranges")
    if packet_count + missing_packets != 90:
        raise ValueError("serialized scan packet counts do not total one revolution")
    if valid_points + invalid_points + missing_points != 360:
        raise ValueError("serialized scan point counts do not total 360")
    if missing_points != missing_packets * 4:
        raise ValueError("serialized scan missing-point count is inconsistent")
    if duplicate_packets or out_of_order_packets:
        raise ValueError("serialized scan contains duplicate or reordered packets")
    return {
        "type": "scan",
        "protocol": "lds02rr-usb.v1",
        "n": 360,
        "range_unit": "mm",
        "angle_mapping": "driver_callback_degrees",
        "invalid_range_mm": 0,
        "target_board": "ORC_K2",
        "lidar_model": "LDS02RR",
        "scan_time_us": scan_time_us,
        "scan_hz": 1_000_000.0 / scan_time_us,
        "packet_count": packet_count,
        "missing_packets": missing_packets,
        "duplicate_packets": duplicate_packets,
        "out_of_order_packets": out_of_order_packets,
        "checksum_errors": checksum_errors,
        "valid_points": valid_points,
        "invalid_points": invalid_points,
        "missing_points": missing_points,
        "dropped_scans": 0,
        "coverage": valid_points / 360.0,
        "ranges_mm": ranges,
        "quality": quality,
    }


def _valid_discovery_payload(payload: bytes) -> bool:
    return len(payload) == 32 and BOOT_CAPS.unpack(payload) == (
        0x4B32, 1, 0, 0, UNPROVISIONED_BUILD_ID, 0, 0,
    )


def _validate_key(key: bytes) -> None:
    if not isinstance(key, bytes) or len(key) < 32 or not key.isascii():
        raise ValueError("USB key must contain at least 32 ASCII bytes")


def derive_usb_key(drive_secret: bytes) -> bytes:
    """Derive an ASCII transport key, domain-separated from the ORCD v4 key."""
    _validate_key(drive_secret)
    return hmac.digest(drive_secret, b"ORC-USB-TRANSPORT-v1", "sha256").hex().encode("ascii")


def encode_record(record: Record, key: bytes) -> bytes:
    """Encode one record as a bounded COBS frame with HMAC-SHA256."""
    _validate_key(key)
    if not isinstance(record, Record):
        raise TypeError("record must be a Record")
    if not record.authenticated:
        raise ValueError("unsigned discovery must use encode_discovery_record")
    header = HEADER.pack(
        MAGIC,
        VERSION,
        int(record.channel),
        record.flags,
        0,
        record.epoch,
        record.seq,
        len(record.payload),
    )
    body = header + record.payload
    raw = body + hmac.digest(key, body, "sha256")
    frame = _cobs_encode(raw) + b"\x00"
    if len(frame) > MAX_ENCODED_FRAME:
        raise ValueError("encoded frame exceeds bound")
    return frame


def encode_discovery_record(record: Record) -> bytes:
    """Encode the sole unsigned record type: minimal, fixed-size BOOT_CAPS."""
    if (
        record.authenticated
        or record.channel != Channel.BOOT_CAPS
        or record.epoch != 0
        or record.seq != 0
        or not _valid_discovery_payload(record.payload)
    ):
        raise ValueError("only unsigned BOOT_CAPS discovery is allowed")
    header = HEADER.pack(MAGIC, VERSION, int(record.channel), 0, 0, 0, 0, len(record.payload))
    raw = header + record.payload + bytes(TAG_SIZE)
    return _cobs_encode(raw) + b"\x00"


def _cobs_encode(data: bytes) -> bytes:
    """Return COBS bytes without the zero delimiter."""
    output = bytearray((0,))
    code_index = 0
    code = 1
    for byte in data:
        if byte == 0:
            output[code_index] = code
            code_index = len(output)
            output.append(0)
            code = 1
        else:
            output.append(byte)
            code += 1
            if code == 0xFF:
                output[code_index] = code
                code_index = len(output)
                output.append(0)
                code = 1
    output[code_index] = code
    return bytes(output)


def _cobs_decode(encoded: bytes) -> bytes:
    """Decode one delimiter-free COBS frame, rejecting malformed runs."""
    if not encoded:
        raise ValueError("empty COBS frame")
    output = bytearray()
    offset = 0
    while offset < len(encoded):
        code = encoded[offset]
        if code == 0:
            raise ValueError("zero inside COBS frame")
        offset += 1
        end = offset + code - 1
        if end > len(encoded):
            raise ValueError("truncated COBS run")
        output.extend(encoded[offset:end])
        offset = end
        if code != 0xFF and offset < len(encoded):
            output.append(0)
        if len(output) > MAX_RAW_RECORD:
            raise ValueError("decoded frame exceeds bound")
    return bytes(output)


def _sequence_is_after(sequence: int, previous: int) -> bool:
    delta = (sequence - previous) & _U32_MASK
    return 0 < delta < _SEQUENCE_HALF_RANGE


class StreamDecoder:
    """Incremental parser with fixed frame storage and per-epoch replay checks."""

    def __init__(
        self,
        key: bytes | None,
        *,
        expected_epoch: int | None = None,
        after_seq: int = 0,
    ) -> None:
        if key is not None:
            _validate_key(key)
        if expected_epoch is not None and not 0 < expected_epoch <= _U32_MASK:
            raise ValueError("expected epoch must be a nonzero uint32")
        if not 0 <= after_seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        self._key = key
        self._expected_epoch = expected_epoch
        self._last_seq = after_seq
        self._has_sequence = after_seq != 0
        self._encoded = bytearray()
        self._discard_until_delimiter = False
        self.sequence_gaps = 0
        self.sequence_reorders = 0

    def set_session(self, epoch: int, *, after_seq: int = 0) -> None:
        """Bind a new authenticated session and discard partial prior bytes."""
        if not 0 < epoch <= _U32_MASK:
            raise ValueError("epoch must be a nonzero uint32")
        if not 0 <= after_seq <= _U32_MASK:
            raise ValueError("sequence must be a uint32")
        self._expected_epoch = epoch
        self._last_seq = after_seq
        self._has_sequence = after_seq != 0
        self.sequence_gaps = 0
        self.sequence_reorders = 0
        self.reset_partial()

    def reset_partial(self) -> None:
        """Discard a timed-out or interrupted frame without changing replay state."""
        self._encoded.clear()
        self._discard_until_delimiter = False

    def feed(self, chunk: bytes) -> list[Record]:
        """Consume bytes and return only complete, authenticated, fresh records."""
        if not isinstance(chunk, bytes):
            raise TypeError("chunk must be bytes")
        records = []
        for byte in chunk:
            if byte == 0:
                if self._discard_until_delimiter:
                    self._discard_until_delimiter = False
                    self._encoded.clear()
                    continue
                if self._encoded:
                    record = self._decode_frame(bytes(self._encoded))
                    if record is not None:
                        records.append(record)
                self._encoded.clear()
                continue
            if self._discard_until_delimiter:
                continue
            if len(self._encoded) >= MAX_ENCODED_FRAME - 1:
                self._encoded.clear()
                self._discard_until_delimiter = True
                continue
            self._encoded.append(byte)
        return records

    def _decode_frame(self, encoded: bytes) -> Record | None:
        try:
            raw = _cobs_decode(encoded)
        except ValueError:
            return None
        if len(raw) < HEADER_SIZE + TAG_SIZE or len(raw) > MAX_RAW_RECORD:
            return None
        magic, version, channel_value, flags, reserved, epoch, seq, length = HEADER.unpack_from(raw)
        if (magic != MAGIC or version != VERSION or flags & ~KNOWN_FLAGS
                or reserved != 0):
            return None
        if length > MAX_PAYLOAD or len(raw) != HEADER_SIZE + length + TAG_SIZE:
            return None
        try:
            channel = Channel(channel_value)
        except ValueError:
            return None
        body = raw[:-TAG_SIZE]
        tag = raw[-TAG_SIZE:]
        is_discovery = (
            channel == Channel.BOOT_CAPS
            and epoch == 0
            and seq == 0
            and flags == 0
            and length == 32
            and tag == bytes(TAG_SIZE)
        )
        if is_discovery:
            try:
                return Record(
                    channel, epoch, seq, raw[HEADER_SIZE:-TAG_SIZE],
                    authenticated=False, flags=flags,
                )
            except (TypeError, ValueError):
                return None
        if self._key is None or not hmac.compare_digest(
            hmac.digest(self._key, body, "sha256"), tag,
        ):
            return None
        if not epoch or (self._expected_epoch is not None and epoch != self._expected_epoch):
            return None
        if self._has_sequence:
            delta = (seq - self._last_seq) & _U32_MASK
            if not 0 < delta < _SEQUENCE_HALF_RANGE:
                self.sequence_reorders += 1
                return None
            if delta > 1:
                self.sequence_gaps += delta - 1
        if not self._has_sequence and seq == 0:
            return None
        record = Record(
            channel, epoch, seq, raw[HEADER_SIZE:-TAG_SIZE],
            authenticated=True, flags=flags,
        )
        self._expected_epoch = epoch
        self._last_seq = seq
        self._has_sequence = True
        return record


def fragment_scan(
    lidar_boot_id: int,
    scan_seq: int,
    start_us: int,
    end_us: int,
    scan: bytes,
) -> list[bytes]:
    """Split one bounded scan, retaining its source and acquisition times."""
    for name, value in (
        ("LiDAR boot id", lidar_boot_id),
        ("scan sequence", scan_seq),
        ("scan start time", start_us),
        ("scan end time", end_us),
    ):
        if not 0 <= value <= _U32_MASK:
            raise ValueError(f"{name} must be a uint32")
    if not isinstance(scan, bytes) or not scan:
        raise ValueError("scan must be nonempty bytes")
    if len(scan) > MAX_SCAN_SIZE:
        raise ValueError("scan exceeds maximum size")
    count = (len(scan) + MAX_SCAN_FRAGMENT_DATA - 1) // MAX_SCAN_FRAGMENT_DATA
    if count > MAX_SCAN_FRAGMENTS:
        raise ValueError("scan exceeds fragment maximum")
    return [
        SCAN_FRAGMENT_HEADER.pack(
            lidar_boot_id, scan_seq, start_us, end_us, index, count,
        )
        + scan[index * MAX_SCAN_FRAGMENT_DATA : (index + 1) * MAX_SCAN_FRAGMENT_DATA]
        for index in range(count)
    ]


def _parse_scan_fragment(payload: bytes) -> tuple[int, int, int, int, int, int, bytes]:
    if not SCAN_FRAGMENT_HEADER.size < len(payload) <= MAX_PAYLOAD:
        raise ValueError("invalid scan fragment length")
    lidar_boot_id, scan_seq, start_us, end_us, index, count = (
        SCAN_FRAGMENT_HEADER.unpack_from(payload)
    )
    if not 1 <= count <= MAX_SCAN_FRAGMENTS or index >= count:
        raise ValueError("invalid scan fragment index/count")
    data = payload[SCAN_FRAGMENT_HEADER.size :]
    if not data:
        raise ValueError("empty scan fragment")
    if index < count - 1 and len(data) != MAX_SCAN_FRAGMENT_DATA:
        raise ValueError("non-final scan fragment must be full sized")
    return lidar_boot_id, scan_seq, start_us, end_us, index, count, data


class ScanReassembler:
    """One-scan bounded assembler; missing, reordered or mixed fragments fail closed."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """Drop any incomplete scan, for example after reconnect or reboot."""
        self._epoch: int | None = None
        self._lidar_boot_id: int | None = None
        self._scan_seq: int | None = None
        self._start_us: int | None = None
        self._end_us: int | None = None
        self._count = 0
        self._next_index = 0
        self._data = bytearray()

    def add(self, record: Record) -> tuple[int, int, int, int, bytes] | None:
        """Add one authenticated SCAN record; return a complete scan once."""
        if record.channel != Channel.SCAN or not record.authenticated:
            raise ValueError("record is not an authenticated SCAN")
        try:
            lidar_boot_id, scan_seq, start_us, end_us, index, count, data = (
                _parse_scan_fragment(record.payload)
            )
        except ValueError:
            self.reset()
            raise
        if index == 0:
            self.reset()
            self._epoch = record.epoch
            self._lidar_boot_id = lidar_boot_id
            self._scan_seq = scan_seq
            self._start_us = start_us
            self._end_us = end_us
            self._count = count
        if (
            self._epoch != record.epoch
            or self._lidar_boot_id != lidar_boot_id
            or self._scan_seq != scan_seq
            or self._start_us != start_us
            or self._end_us != end_us
            or self._count != count
            or index != self._next_index
        ):
            self.reset()
            raise ValueError("scan fragment order or generation mismatch")
        if len(self._data) + len(data) > MAX_SCAN_SIZE:
            self.reset()
            raise ValueError("reassembled scan exceeds maximum")
        self._data.extend(data)
        self._next_index += 1
        if self._next_index != self._count:
            return None
        result = (
            lidar_boot_id, scan_seq, start_us, end_us, bytes(self._data),
        )
        self.reset()
        return result
