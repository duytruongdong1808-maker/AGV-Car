import copy
import json
import math

import pytest

from vehicle_lidar.odometry import (
    fetch_odometry, planar_covariance, validate_odometry, validate_telemetry_url, yaw_quaternion,
)


def telemetry():
    return {
        "control": {"snapshot_stale": False},
        "calibration": {"odometry_ready": True},
        "odometry": {"valid": True, "status": "ready", "x": 1.2, "y": -0.5,
                     "yaw": math.pi / 2, "vx": 0.2, "vy": -0.1, "wz": 0.3},
    }


def test_measured_pose_and_body_twist_are_preserved():
    sample = validate_odometry(telemetry(), 10.0)
    assert (sample.x, sample.y, sample.vx, sample.vy, sample.wz) == (1.2, -0.5, 0.2, -0.1, 0.3)
    z, w = yaw_quaternion(sample.yaw)
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))


@pytest.mark.parametrize("field,value", [
    ("valid", False), ("valid", 1), ("status", "calibration-missing"),
    ("x", math.nan), ("yaw", math.inf), ("vy", True), ("wz", None),
])
def test_bad_odometry_cannot_be_published(field, value):
    payload = telemetry()
    payload["odometry"][field] = value
    with pytest.raises(ValueError):
        validate_odometry(payload, 10.0)


def test_stale_or_uncalibrated_and_scan_only_records_are_rejected():
    for section, field in (("control", "snapshot_stale"), ("calibration", "odometry_ready")):
        payload = copy.deepcopy(telemetry())
        payload[section][field] = section == "control"
        with pytest.raises(ValueError):
            validate_odometry(payload, 10.0)
        del payload[section]
        with pytest.raises(ValueError):
            validate_odometry(payload, 10.0)
    with pytest.raises(ValueError):
        validate_odometry({"type": "scan", "ranges_mm": [1] * 360}, 10.0)


def test_planar_covariance_marks_unobserved_axes_and_keeps_lateral_variance():
    covariance = planar_covariance([0.1, 0.2, 0.3])
    assert len(covariance) == 36
    assert [covariance[i] for i in (0, 7, 35)] == [0.1, 0.2, 0.3]
    assert all(covariance[i] == 1e6 for i in (14, 21, 28))
    with pytest.raises(ValueError):
        planar_covariance([0.1, math.nan, 0.3])


@pytest.mark.parametrize("url", ["file:///status", "http://", "http://user:secret@robot/status"])
def test_invalid_telemetry_url_is_rejected(url):
    with pytest.raises(ValueError):
        validate_telemetry_url(url)


@pytest.mark.parametrize("oversized", [False, True])
def test_http_response_is_bounded_and_stamped_at_request_midpoint(monkeypatch, oversized):
    from vehicle_lidar import odometry

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            pass

        def read(self, limit):
            assert limit == 65537
            return b"x" * limit if oversized else json.dumps(telemetry()).encode()

    class Opener:
        def open(self, url, timeout):
            assert url == "http://robot/status" and timeout == 0.5
            return Response()

    clock = iter([10.0, 10.2])
    monkeypatch.setattr(odometry, "build_opener", lambda *_args: Opener())
    monkeypatch.setattr(odometry.time, "monotonic", lambda: next(clock))
    if oversized:
        with pytest.raises(ValueError, match="64 KiB"):
            fetch_odometry("http://robot/status", 0.5)
    else:
        assert fetch_odometry("http://robot/status", 0.5).acquired_monotonic == pytest.approx(10.1)


def test_hardware_status_message_allowlists_keys():
    from vehicle_lidar.odometry import hardware_status_message

    message = json.loads(hardware_status_message(
        {"source_revision": "private", "hardware": {"ready": True}}, 0.12356))
    assert message == {"version": 1, "age_s": 0.124, "status": {"hardware": {"ready": True}}}


def test_hardware_status_message_rejects_oversize():
    from vehicle_lidar.odometry import hardware_status_message

    assert hardware_status_message({"resources": "x" * 20000}, 0.0) is None
    assert hardware_status_message([], 0.0) is None
