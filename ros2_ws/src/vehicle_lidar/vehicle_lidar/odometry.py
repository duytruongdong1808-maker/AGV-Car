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


def validate_telemetry_url(url: str) -> str:
    parsed = urlsplit(url)
    if (parsed.scheme not in ("http", "https") or not parsed.hostname or
            parsed.username or parsed.password or parsed.fragment):
        raise ValueError("telemetry_url must be an HTTP(S) /status URL without credentials")
    return url


def fetch_odometry(url: str, timeout_s: float) -> OdometrySample:
    # The robot is a direct LAN endpoint, independent of system HTTP proxies.
    opener = build_opener(ProxyHandler({}))
    started = time.monotonic()
    with opener.open(url, timeout=timeout_s) as response:
        raw = response.read(65537)
    received = time.monotonic()
    if len(raw) > 65536:
        raise ValueError("Telemetry response exceeds 64 KiB")
    # Current firmware exposes freshness but no acquisition timestamp in /status.
    return validate_odometry(json.loads(raw), (started + received) / 2.0)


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
