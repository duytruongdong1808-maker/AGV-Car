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
    if (not isinstance(status, dict) or type(age_s) not in (int, float)
            or not math.isfinite(age_s) or age_s < 0.0):
        return None
    keys = ("protocol", "firmware", "state", "fault", "stop_reason", "control",
            "calibration", "hardware", "battery_v", "command", "motor_duty", "encoders",
            "imu", "odometry", "resources")
    message = json.dumps({"version": 1, "age_s": round(age_s, 3),
                          "status": {key: status[key] for key in keys if key in status}})
    return message if len(message.encode("utf-8")) <= 16384 else None


def usb_hardware_status_message(
    sample: dict,
    age_s: float,
    *,
    build_id: str,
) -> str | None:
    """Map the fixed USB hardware snapshot into the shared safety schema.

    The v2 hardware snapshot carries the control-loop stop reason directly,
    so this report does not depend on Drive Link or odometry publication.
    """
    if not isinstance(sample, dict) or not isinstance(build_id, str) or not build_id:
        return None
    bits = sample.get("bits")
    command = sample.get("command")
    odometry = sample.get("odometry")
    duty = sample.get("motor_duty")
    if (not isinstance(bits, dict) or not isinstance(command, dict)
            or not isinstance(odometry, dict) or not isinstance(duty, list)
            or len(duty) != 4 or not isinstance(sample.get("stop_reason"), str)):
        return None
    status = {
        "protocol": "orc-usb-v1",
        "firmware": build_id,
        "state": sample.get("state"),
        "fault": sample.get("fault"),
        "stop_reason": sample["stop_reason"],
        "control": {
            "snapshot_stale": bits.get("snapshot_stale"),
            "deadline_ok": bits.get("control_deadline_ok"),
            "armed": bits.get("armed"),
            "motion_enabled": bits.get("motion_enabled"),
            "auto_locked": bits.get("auto_locked"),
            "ps4_active": bits.get("ps4_active"),
        },
        "calibration": {
            "drive_ready": bits.get("drive_calibration_ready"),
            "odometry_ready": bits.get("odometry_calibration_ready"),
        },
        "hardware": {
            "motor_driver": bits.get("motor_driver_ready"),
            "motor_driver_io_ok": bits.get("motor_driver_io_ok"),
            "ps4_receiver_ready": bits.get("ps4_receiver_ready"),
            "ps4_connected": bits.get("ps4_connected"),
            "imu": bits.get("imu_ready"),
            "heartbeat": bits.get("heartbeat_alive"),
            "loop_task_watchdog": bits.get("control_watchdog_ready"),
        },
        "battery_v": sample.get("battery_v"),
        "command": command,
        "motor_duty": duty,
        "odometry": {
            "status": "ready" if bits.get("odometry_valid") else "invalid",
            "valid": bits.get("odometry_valid"),
            **odometry,
        },
    }
    return hardware_status_message(status, age_s)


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
