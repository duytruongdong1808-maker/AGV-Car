"""USB odometry validation without ROS, USB hardware or Wi-Fi."""
import copy
import unittest

from vehicle_lidar.odometry import usb_odometry_sample


class UsbOdometryTests(unittest.TestCase):
    def setUp(self):
        self.frame = {
            "sensor_transport": "usb",
            "capture_source": "live",
            "bridge_received_monotonic_ns": 10_000_000_000,
            "usb_odometry": {
                "sample_age_us": 20_000,
                "control": {"snapshot_stale": False},
                "calibration": {"odometry_ready": True},
                "odometry": {
                    "status": "ready", "valid": True,
                    "x": 1.25, "y": 0, "yaw": 0,
                    "vx": 0.1, "vy": 0, "wz": 0,
                },
            },
        }

    def test_preserves_odometry_and_sample_age(self):
        x = usb_odometry_sample(self.frame, 10_030_000_000)
        self.assertEqual(x.x, 1.25)
        self.assertAlmostEqual(x.acquired_monotonic, 9.98)

    def test_invalid_or_missing_telemetry_fails_closed(self):
        for root, key, value in [
            ((), "capture_source", "replay"),
            ((), "sensor_transport", "wifi"),
            ((), "usb_odometry", None),
            (("usb_odometry",), "sample_age_us", True),
            (("usb_odometry",), "sample_age_us", 250_000),
            (("usb_odometry", "control"), "snapshot_stale", True),
            (("usb_odometry", "calibration"), "odometry_ready", False),
            (("usb_odometry", "odometry"), "x", float("nan")),
        ]:
            with self.subTest(key=key, value=value):
                frame = copy.deepcopy(self.frame)
                target = frame
                for part in root:
                    target = target[part]
                target[key] = value
                with self.assertRaises(ValueError):
                    usb_odometry_sample(frame, 10_030_000_000)

    def test_rejects_old_or_future_bridge_frame(self):
        for now in (10_490_000_000, 9_999_000_000):
            with self.subTest(now=now), self.assertRaises(ValueError):
                usb_odometry_sample(self.frame, now)
