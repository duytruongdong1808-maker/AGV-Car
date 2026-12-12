"""Validate measured ORC /status odometry independently of ROS."""

from dataclasses import dataclass
import json
import math
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, build_opener


@dataclass(frozen=True)
class OdometrySample:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float
    acquired_monotonic: float


def validate_odometry(payload: dict, acquired_monotonic: float) -> OdometrySample:
    if not isinstance(payload, dict):
        raise ValueError("Telemetry must be a JSON object")
    control = payload.get("control")
    calibration = payload.get("calibration")
    odometry = payload.get("odometry")
    if not isinstance(control, dict) or control.get("snapshot_stale") is not False:
        raise ValueError("ORC control snapshot is stale or freshness is unavailable")
    if not isinstance(calibration, dict) or calibration.get("odometry_ready") is not True:
        raise ValueError("ORC odometry calibration is not ready")
    if (not isinstance(odometry, dict) or odometry.get("valid") is not True or
            odometry.get("status") != "ready"):
        raise ValueError("ORC odometry is not valid/ready")
    values = {}
    for field in ("x", "y", "yaw", "vx", "vy", "wz"):
        value = odometry.get(field)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"Odometry {field} must be finite and numeric")
        values[field] = float(value)
    return OdometrySample(**values, acquired_monotonic=acquired_monotonic)


def usb_odometry_sample(frame: dict, now_ns: int) -> OdometrySample:
    """Accept only fresh odometry carried by a live USB scan."""
    if frame.get("capture_source") != "live" or frame.get("sensor_transport") != "usb":
        raise ValueError("Odometry requires a live USB frame")
    status = frame.get("usb_odometry")
    if not isinstance(status, dict):
        raise ValueError("USB frame has no odometry; check the firmware build")
    age_us = status.get("sample_age_us")
    received_ns = frame.get("bridge_received_monotonic_ns")
    if (type(age_us) is not int or not 0 <= age_us < 250_000 or
            type(received_ns) is not int or not 0 < received_ns <= now_ns or
            now_ns - received_ns + age_us * 1000 > 500_000_000):
        raise ValueError("USB odometry timing is stale or invalid")
    return validate_odometry(status, (received_ns - age_us * 1000) / 1e9)


def validate_telemetry_url(url: str) -> str:
    parsed = urlsplit(url)
    if (parsed.scheme not in ("http", "https") or not parsed.hostname or
            parsed.username or parsed.password or parsed.fragment):
        raise ValueError("telemetry_url must be an HTTP(S) /status URL without credentials")
    return url


def fetch_status(url: str, timeout_s: float) -> tuple[dict, float]:
    # The robot is a direct LAN endpoint, independent of system HTTP proxies.
    opener = build_opener(ProxyHandler({}))
    started = time.monotonic()
    with opener.open(url, timeout=timeout_s) as response:
        raw = response.read(65537)
    received = time.monotonic()
    if len(raw) > 65536:
        raise ValueError("Telemetry response exceeds 64 KiB")
    # Current firmware exposes freshness but no acquisition timestamp in /status.
    payload = json.loads(raw)
    if not isinstance(payload, dict):
        raise ValueError("Telemetry must be a JSON object")
    return payload, (started + received) / 2.0


def fetch_odometry(url: str, timeout_s: float) -> OdometrySample:
    return validate_odometry(*fetch_status(url, timeout_s))


def hardware_status_message(status: dict, age_s: float) -> str | None:
    if not isinstance(status, dict):
        return None
    keys = ("protocol", "firmware", "state", "fault", "stop_reason", "control",
            "calibration", "hardware", "battery_v", "command", "motor_duty", "encoders",
            "imu", "odometry", "resources")
    message = json.dumps({"version": 1, "age_s": round(age_s, 3),
                          "status": {key: status[key] for key in keys if key in status}})
    return message if len(message.encode("utf-8")) <= 16384 else None


def yaw_quaternion(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def planar_covariance(variances) -> list[float]:
    if len(variances) != 3 or any(
        type(v) not in (int, float) or not math.isfinite(v) or v <= 0
        for v in variances
    ):
        raise ValueError("Planar variances must contain three finite positive numbers")
    covariance = [0.0] * 36
    for axis, variance in zip((0, 1, 5), variances):
        covariance[axis * 6 + axis] = float(variance)
    for axis in (2, 3, 4):
        covariance[axis * 6 + axis] = 1e6
    return covariance
