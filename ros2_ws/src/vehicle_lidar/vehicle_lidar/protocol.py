"""Shared, ROS-independent framing and LaserScan conversion for LDS02RR."""

from __future__ import annotations

import json
import math
from typing import Any


PROTOCOL_VERSION = "lds02rr-usb.v1"
SCAN_SLOTS = 360
ORC_K2_FIRMWARE = "orc-lds02rr-8"
ORC_K2_CONTROL_REVISION = 3
ORC_K2_MIN_TARGET_HZ = 5.0
ORC_K2_MAX_TARGET_HZ = 6.0
ORC_K2_TARGET_HZ = 5.0
# External TB6612 on the Grove D5/D6 port: yellow D5 (GPIO8) drives PWMA and
# white D6 (GPIO9) receives LiDAR TX. AIN1/STBY tied to 3V3, so no direction GPIO.
ORC_K2_DIR_GPIO = -1
ORC_K2_MOTOR_PORT = "D5"
ORC_K2_MOTOR_DRIVER = "TB6612FNG"
ORC_K2_BENCH_MAX_DUTY = 1.0
BOARD_PINS = {"S3_N16R8": (16, 15), "ORC_K2": (9, 8)}
MAX_RANGE_MM = 16383
MAX_JSON_LINE_BYTES = 16 * 1024


class ProtocolError(ValueError):
    """A malformed or incompatible LDS02RR protocol message."""


class JsonLineBuffer:
    """Bounded newline framing for partial and coalesced USB/TCP reads."""

    def __init__(self, max_line_bytes: int = MAX_JSON_LINE_BYTES) -> None:
        self.max_line_bytes = max_line_bytes
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        if not isinstance(data, (bytes, bytearray)):
            raise TypeError("NDJSON input must be bytes")
        self._buffer.extend(data)
        lines: list[bytes] = []
        while True:
            newline = self._buffer.find(b"\n")
            if newline < 0:
                if len(self._buffer) > self.max_line_bytes:
                    self._buffer.clear()
                    raise ProtocolError("NDJSON line exceeds the 16 KiB limit")
                break
            if newline > self.max_line_bytes:
                del self._buffer[:newline + 1]
                raise ProtocolError("NDJSON line exceeds the 16 KiB limit")
            line = bytes(self._buffer[:newline]).rstrip(b"\r")
            del self._buffer[:newline + 1]
            if line:
                lines.append(line)
        return lines

    @property
    def pending_bytes(self) -> int:
        return len(self._buffer)


def decode_console_line(line: bytes) -> dict[str, Any] | None:
    """Decode protocol JSON and ignore legacy human-readable console lines."""
    stripped = line.strip()
    if not stripped.startswith(b"{"):
        return None
    try:
        message = json.loads(stripped.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ProtocolError(f"Malformed JSON Lines record: {error}") from error
    if not isinstance(message, dict):
        raise ProtocolError("JSON Lines record must be an object")
    return message


def validate_hello(message: dict[str, Any]) -> dict[str, Any]:
    if message.get("type") != "hello":
        raise ProtocolError("Expected a firmware hello record")
    if message.get("protocol") != PROTOCOL_VERSION:
        raise ProtocolError(
            f"Unsupported protocol {message.get('protocol')!r}; "
            f"expected {PROTOCOL_VERSION}"
        )
    required = ("firmware", "target_board", "mac", "lidar_model", "motor")
    missing = [name for name in required if not isinstance(message.get(name), str)]
    if missing:
        raise ProtocolError(f"Hello record lacks string fields: {', '.join(missing)}")
    for name in ("rx_gpio", "pwm_gpio", "uart_baud", "scan_slots"):
        if type(message.get(name)) is not int:
            raise ProtocolError(f"Hello field {name} must be an integer")
    if message["scan_slots"] != SCAN_SLOTS or message.get("range_unit") != "mm":
        raise ProtocolError("Firmware scan size or range unit is incompatible")
    if message.get("angle_mapping") != "driver_callback_degrees":
        raise ProtocolError("Firmware angle mapping is unknown; no implicit inversion is allowed")
    if message.get("invalid_range_mm") != 0:
        raise ProtocolError("Protocol requires zero to mean missing/invalid")
    return message


def validate_status(message: dict[str, Any]) -> dict[str, Any]:
    if message.get("type") != "status" or message.get("protocol") != PROTOCOL_VERSION:
        raise ProtocolError("Expected a compatible firmware status record")
    if not isinstance(message.get("motor"), str):
        raise ProtocolError("Status record lacks motor state")
    if type(message.get("pwm_ready")) is not bool or type(message.get("pwm_fault")) is not bool:
        raise ProtocolError("Status record has invalid PWM readiness fields")
    return message


def orc_identity_matches(record: dict[str, Any]) -> bool:
    rx_gpio, pwm_gpio = BOARD_PINS["ORC_K2"]
    return (record.get("rx_gpio") == rx_gpio and
            record.get("pwm_gpio") == pwm_gpio and
            record.get("dir_gpio") == ORC_K2_DIR_GPIO and
            record.get("motor_port") == ORC_K2_MOTOR_PORT and
            record.get("motor_driver") == ORC_K2_MOTOR_DRIVER)


def _check_orc_power(record: dict[str, Any]) -> None:
    verified_raw = record.get("motor_power_validated")
    bench_raw = record.get("motor_bench_override")
    verified = verified_raw is True
    bench = bench_raw is True
    control = record.get("motor_control")
    maximum = record.get("max_duty")
    if record.get("target_board") == "ORC_K2":
        if record.get("firmware") != ORC_K2_FIRMWARE or not orc_identity_matches(record):
            raise ProtocolError(
                "LiDAR motor locked: ORC_K2 firmware v8 mapping RX9(D6)/PWM8(D5) "
                "with external TB6612FNG is required"
            )
        control_revision = record.get("firmware_control_revision")
        if type(control_revision) is not int:
            raise ProtocolError(
                "LiDAR motor locked: ORC_K2 firmware control revision 3 is missing or invalid; "
                "upload the updated ORC_K2 firmware and confirm revision 3 in hello/status"
            )
        if control_revision != ORC_K2_CONTROL_REVISION:
            raise ProtocolError(
                f"LiDAR motor locked: ORC_K2 firmware control revision 3 is required "
                f"(reported {control_revision}); "
                "upload the updated ORC_K2 firmware and confirm revision 3 in hello/status"
            )
        numeric_maximum = type(maximum) in (int, float) and math.isfinite(maximum)
        target_hz = record.get("target_hz")
        valid_target = (type(target_hz) in (int, float) and math.isfinite(target_hz) and
                        ORC_K2_MIN_TARGET_HZ <= target_hz <= ORC_K2_MAX_TARGET_HZ)
        bench_pid = (verified_raw is False and bench_raw is True and control == "pid" and
                     numeric_maximum and math.isclose(maximum, ORC_K2_BENCH_MAX_DUTY) and
                     valid_target)
        calibrated = (verified_raw is True and bench_raw is False and control == "pid" and
                      numeric_maximum and 0 < maximum <= 0.8 and valid_target)
        if not (bench_pid or calibrated):
            raise ProtocolError(
                "LiDAR motor locked: ORC_K2 v8 requires bench (100%) or calibrated PID at 5-6 Hz"
            )
        return

    fixed_full = control == "fixed_full"
    ceiling = 1.0 if bench and fixed_full else 0.3 if bench else 0.8
    if (verified == bench or control not in (None, "pid", "fixed_full") or
            type(maximum) not in (int, float) or not math.isfinite(maximum) or
            not 0 < maximum <= ceiling or
            (fixed_full and (not bench or maximum != 1.0))):
        raise ProtocolError("M4 locked: inconsistent or unverified motor power mode")


def orc_power_allowed(record: dict[str, Any]) -> bool:
    try:
        _check_orc_power(record)
        return True
    except ProtocolError:
        return False


def check_start_safety(
    hello: dict[str, Any],
    status: dict[str, Any],
    expected_board: str = "S3_N16R8",
    expected_rx_gpio: int | None = None,
    expected_pwm_gpio: int | None = None,
) -> None:
    """Raise unless the explicit motor-start target and STOP state match."""
    validate_hello(hello)
    validate_status(status)
    if expected_board not in BOARD_PINS:
        raise ProtocolError("Unknown board profile; no implicit motor pin mapping")
    rx, pwm = BOARD_PINS[expected_board]
    expected_rx_gpio = rx if expected_rx_gpio is None else expected_rx_gpio
    expected_pwm_gpio = pwm if expected_pwm_gpio is None else expected_pwm_gpio
    if hello["target_board"] != expected_board:
        raise ProtocolError(
            f"Refusing motor start: target {hello['target_board']!r}, "
            f"expected {expected_board!r}"
        )
    if hello["lidar_model"] != "LDS02RR":
        raise ProtocolError("Refusing motor start for an unexpected LiDAR model")
    if expected_board == "ORC_K2" and any(
            record.get("firmware") != ORC_K2_FIRMWARE for record in (hello, status)):
        raise ProtocolError("Refusing ORC_K2 motor start: firmware v8 is required")
    if hello["rx_gpio"] != expected_rx_gpio or hello["pwm_gpio"] != expected_pwm_gpio:
        raise ProtocolError("Refusing motor start: firmware pin identity does not match")
    if status.get("target_board") != expected_board:
        raise ProtocolError("Refusing motor start: status target differs from hello")
    if status["motor"] != "STOP":
        raise ProtocolError(f"Refusing motor start: current motor state is {status['motor']}")
    if not status["pwm_ready"] or status["pwm_fault"]:
        raise ProtocolError("Refusing motor start: PWM is not ready or has a fault")
    if expected_board == "ORC_K2":
        for record in (hello, status):
            if not orc_identity_matches(record):
                raise ProtocolError("Refusing motor start: ORC D3/TB6612 identity does not match")
            _check_orc_power(record)
        if status["max_duty"] != hello["max_duty"]:
            raise ProtocolError("Refusing motor start: inconsistent verified duty limit")
        for flag in ("motor_power_validated", "motor_bench_override", "motor_control", "target_hz"):
            if status.get(flag) != hello.get(flag):
                raise ProtocolError("Refusing motor start: inconsistent power mode")


def sequence_delta(new_seq: int, old_seq: int) -> int:
    """Return uint32 forward delta; 0 or >=2^31 means duplicate/stale."""
    if not 0 <= new_seq <= 0xFFFFFFFF or not 0 <= old_seq <= 0xFFFFFFFF:
        raise ValueError("sequence values must be uint32")
    return (new_seq - old_seq) & 0xFFFFFFFF


def bridge_frame_age_s(scan: dict[str, Any], now_monotonic_ns: int) -> float:
    """Measure TCP backlog age with bridge and ROS in the same OS clock domain."""
    received = scan.get("bridge_received_monotonic_ns")
    if type(received) is not int or received < 0:
        raise ProtocolError("TCP frame lacks bridge_received_monotonic_ns")
    if type(now_monotonic_ns) is not int or now_monotonic_ns < 0:
        raise ValueError("now_monotonic_ns must be a non-negative integer")
    age_ns = now_monotonic_ns - received
    if age_ns < 0:
        raise ProtocolError("Bridge and ROS monotonic clocks are not in the same domain")
    backlog_ns = scan.get("bridge_backlog_ns", 0)
    if type(backlog_ns) is not int or backlog_ns < 0:
        raise ProtocolError("Invalid Wi-Fi scan backlog")
    return (age_ns + backlog_ns) / 1_000_000_000.0


def require_fresh_bridge_frame(
    scan: dict[str, Any], now_monotonic_ns: int, max_age_s: float
) -> float:
    if not math.isfinite(max_age_s) or max_age_s <= 0:
        raise ValueError("max_age_s must be finite and positive")
    age = bridge_frame_age_s(scan, now_monotonic_ns)
    if age > max_age_s:
        raise ProtocolError(f"stale TCP frame age={age:.3f}s exceeds {max_age_s:.3f}s")
    return age


def validate_scan(message: dict[str, Any]) -> dict[str, Any]:
    if message.get("type") != "scan" or message.get("protocol") != PROTOCOL_VERSION:
        raise ProtocolError("Expected a compatible LDS02RR scan record")
    if message.get("n") != SCAN_SLOTS or message.get("range_unit") != "mm":
        raise ProtocolError("Scan must contain 360 millimetre slots")
    if message.get("angle_mapping") != "driver_callback_degrees":
        raise ProtocolError("Scan angle mapping is unknown; no implicit inversion is allowed")
    if message.get("invalid_range_mm") != 0:
        raise ProtocolError("Zero must represent an unknown/invalid range")
    for name in ("boot_id", "seq", "start_us", "end_us", "scan_time_us"):
        value = message.get(name)
        if type(value) is not int or value < 0:
            raise ProtocolError(f"Scan field {name} must be a non-negative integer")
    for name in ("boot_id", "seq", "start_us", "end_us"):
        if message[name] > 0xFFFFFFFF:
            raise ProtocolError(f"Scan field {name} exceeds uint32")
    if message["scan_time_us"] == 0:
        raise ProtocolError("Scan duration must be measured and positive")
    if message.get("target_board") not in BOARD_PINS:
        raise ProtocolError("Scan target has no supported LDS02RR board profile")
    if message.get("lidar_model") != "LDS02RR":
        raise ProtocolError("Unexpected LiDAR decoder model")

    ranges = message.get("ranges_mm")
    quality = message.get("quality")
    if not isinstance(ranges, list) or len(ranges) != SCAN_SLOTS:
        raise ProtocolError("ranges_mm must contain exactly 360 values")
    if not isinstance(quality, list) or len(quality) != SCAN_SLOTS:
        raise ProtocolError("quality must contain exactly 360 values")
    for value in ranges:
        if type(value) is not int or not 0 <= value <= MAX_RANGE_MM:
            raise ProtocolError("ranges_mm values must be uint14 millimetres")
    for value in quality:
        if type(value) is not int or not 0 <= value <= 65535:
            raise ProtocolError("quality values must be uint16")

    counts: dict[str, int] = {}
    for name in (
        "packet_count", "missing_packets", "duplicate_packets",
        "out_of_order_packets", "checksum_errors", "valid_points",
        "invalid_points", "missing_points", "dropped_scans",
    ):
        value = message.get(name)
        if type(value) is not int or value < 0:
            raise ProtocolError(f"Scan metric {name} must be a non-negative integer")
        counts[name] = value

    valid = sum(value > 0 for value in ranges)
    if counts["valid_points"] != valid:
        raise ProtocolError("valid_points does not match the non-zero range slots")
    if counts["packet_count"] + counts["missing_packets"] != 90:
        raise ProtocolError("packet_count + missing_packets must equal 90")
    if counts["valid_points"] + counts["invalid_points"] + counts["missing_points"] != SCAN_SLOTS:
        raise ProtocolError("valid, sensor-invalid, and missing points must total 360")
    if counts["missing_points"] != counts["missing_packets"] * 4:
        raise ProtocolError("missing_points must match four rays per missing packet")
    if counts["duplicate_packets"] or counts["out_of_order_packets"]:
        raise ProtocolError("A published scan cannot contain duplicate/out-of-order packets")

    coverage = message.get("coverage")
    if type(coverage) not in (int, float) or not math.isfinite(coverage):
        raise ProtocolError("coverage must be finite")
    if not 0.0 <= float(coverage) <= 1.0:
        raise ProtocolError("coverage must be in [0, 1]")
    if abs(float(coverage) - valid / SCAN_SLOTS) > 0.002:
        raise ProtocolError("coverage does not match valid_points")
    scan_hz = message.get("scan_hz")
    if type(scan_hz) not in (int, float) or not math.isfinite(scan_hz) or scan_hz <= 0:
        raise ProtocolError("scan_hz must be finite and positive")
    if abs(float(scan_hz) - 1_000_000.0 / message["scan_time_us"]) > max(0.1, scan_hz * 0.03):
        raise ProtocolError("scan_hz does not match measured scan_time_us")
    return message


def ranges_to_meters(
    ranges_mm: list[int], range_min_m: float, range_max_m: float
) -> list[float]:
    if len(ranges_mm) != SCAN_SLOTS:
        raise ProtocolError("LaserScan conversion requires 360 ranges")
    if not math.isfinite(range_min_m) or not math.isfinite(range_max_m):
        raise ValueError("range limits must be finite")
    if range_min_m < 0 or range_max_m <= range_min_m:
        raise ValueError("range_max_m must be greater than non-negative range_min_m")
    output: list[float] = []
    for value in ranges_mm:
        if type(value) is not int or not 0 <= value <= MAX_RANGE_MM:
            raise ProtocolError("Invalid millimetre range")
        if value == 0:
            output.append(math.nan)
            continue
        meters = value / 1000.0
        output.append(meters if range_min_m <= meters <= range_max_m else math.nan)
    return output


def estimate_acquisition_stamp(
    now_sec: int,
    now_nanosec: int,
    scan_time_us: int,
    latency_compensation_s: float = 0.0,
) -> tuple[int, int]:
    """Estimate first-ray ROS time from receive time minus measured scan span."""
    if type(now_sec) is not int or type(now_nanosec) is not int:
        raise ValueError("ROS time fields must be integers")
    if not 0 <= now_nanosec < 1_000_000_000 or scan_time_us <= 0:
        raise ValueError("Invalid ROS time or scan duration")
    if not math.isfinite(latency_compensation_s) or latency_compensation_s < 0:
        raise ValueError("latency compensation must be finite and non-negative")
    now_ns = now_sec * 1_000_000_000 + now_nanosec
    acquisition_ns = (
        now_ns - scan_time_us * 1000 - round(latency_compensation_s * 1_000_000_000)
    )
    sec, nanosec = divmod(acquisition_ns, 1_000_000_000)
    return sec, nanosec

