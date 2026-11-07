#!/usr/bin/env python3
"""Host-side protocol, geometry, safety, and bounded-queue checks."""

from __future__ import annotations

import math
import threading
import unittest

from vehicle_lidar.protocol import (
    JsonLineBuffer,
    ProtocolError,
    check_start_safety,
    bridge_frame_age_s,
    decode_console_line,
    estimate_acquisition_stamp,
    ranges_to_meters,
    require_fresh_bridge_frame,
    sequence_delta,
    validate_hello,
    validate_scan,
    validate_status,
)
from vehicle_lidar.usb_bridge import ClientQueue, UsbError, cdc_endpoints, prepare_replay_frame


def make_scan(
    valid_points: int = 360,
    invalid_points: int = 0,
    missing_packets: int = 0,
) -> dict:
    missing_points = missing_packets * 4
    ranges = [1000] * valid_points + [0] * (360 - valid_points)
    return {
        "type": "scan",
        "protocol": "lds02rr-usb.v1",
        "firmware": "0.4.0",
        "target_board": "S3_N16R8",
        "lidar_model": "LDS02RR",
        "boot_id": 123,
        "seq": 5,
        "start_us": 100000,
        "end_us": 299000,
        "scan_time_us": 200000,
        "scan_hz": 5.0,
        "n": 360,
        "range_unit": "mm",
        "angle_mapping": "driver_callback_degrees",
        "invalid_range_mm": 0,
        "packet_count": 90 - missing_packets,
        "missing_packets": missing_packets,
        "duplicate_packets": 0,
        "out_of_order_packets": 0,
        "checksum_errors": 0,
        "valid_points": valid_points,
        "invalid_points": invalid_points,
        "missing_points": missing_points,
        "coverage": valid_points / 360,
        "dropped_scans": 0,
        "ranges_mm": ranges,
        "quality": [100] * 360,
    }


class FakeSocket:
    def __init__(self):
        self.entered = threading.Event()
        self.release = threading.Event()

    def settimeout(self, _):
        pass

    def sendall(self, _data):
        self.entered.set()
        self.release.wait(1.0)

    def shutdown(self, _):
        pass

    def close(self):
        self.release.set()


class ProtocolTests(unittest.TestCase):
    def test_ndjson_split_and_multiple_lines(self):
        parser = JsonLineBuffer(max_line_bytes=64)
        self.assertEqual(parser.feed(b'{"a":'), [])
        self.assertEqual(parser.feed(b'1}\r\n{"b":2}\n'), [b'{"a":1}', b'{"b":2}'])
        self.assertEqual(parser.pending_bytes, 0)

    def test_ndjson_rejects_oversized_line(self):
        parser = JsonLineBuffer(max_line_bytes=8)
        with self.assertRaises(ProtocolError):
            parser.feed(b"123456789")

    def test_text_console_is_ignored_and_bad_json_rejected(self):
        self.assertIsNone(decode_console_line(b"MOTOR_STOP reason=test"))
        with self.assertRaises(ProtocolError):
            decode_console_line(b'{"type":')

    def test_dynamic_cdc_descriptor_discovery(self):
        descriptors = bytes([
            9, 4, 0, 0, 0, 2, 2, 1, 0,       # CDC ACM communication interface 0
            5, 0x24, 6, 0, 1,                 # Union: data interface 1
            9, 4, 1, 0, 2, 0x0A, 0, 0, 0,   # CDC data interface 1
            7, 5, 0x81, 2, 64, 0, 0,         # bulk IN
            7, 5, 0x02, 2, 64, 0, 0,         # bulk OUT
        ])
        self.assertEqual(cdc_endpoints(descriptors), (0, 1, 0x81, 0x02))

    def test_bad_cdc_descriptor_rejected(self):
        with self.assertRaises(UsbError):
            cdc_endpoints(bytes([9, 4, 0, 0, 0, 0xFF, 0, 0, 0]))


class ScanTests(unittest.TestCase):
    def test_full_scan_schema_and_ros_units(self):
        scan = validate_scan(make_scan())
        meters = ranges_to_meters(scan["ranges_mm"], 0.0, 16.383)
        self.assertEqual(meters[0], 1.0)
        self.assertEqual(meters[359], 1.0)
        self.assertTrue(all(math.isnan(value) for value in meters[360:]))

    def test_partial_scan_counts_missing_and_sensor_invalid_separately(self):
        scan = validate_scan(make_scan(valid_points=354, invalid_points=2, missing_packets=1))
        self.assertEqual(scan["valid_points"] + scan["invalid_points"] + scan["missing_points"], 360)
        self.assertEqual(scan["missing_points"], 4)

    def test_range_filter_maps_out_of_configured_bounds_to_nan(self):
        values = [100] + [1000] * 358 + [9000]
        output = ranges_to_meters(values, 0.2, 8.0)
        self.assertTrue(math.isnan(output[0]))
        self.assertEqual(output[1], 1.0)
        self.assertTrue(math.isnan(output[359]))

    def test_scan_rejects_wrong_length_coverage_and_bad_slot(self):
        scan = make_scan()
        scan["ranges_mm"] = scan["ranges_mm"][:-1]
        with self.assertRaises(ProtocolError):
            validate_scan(scan)
        scan = make_scan()
        scan["coverage"] = 0.5
        with self.assertRaises(ProtocolError):
            validate_scan(scan)
        scan = make_scan()
        scan["ranges_mm"][0] = -1
        with self.assertRaises(ProtocolError):
            validate_scan(scan)

    def test_ros_acquisition_stamp_uses_measured_scan_span(self):
        self.assertEqual(
            estimate_acquisition_stamp(100, 500, 200000, 0.01),
            (99, 790000500),
        )

    def test_sequence_wrap_duplicate_and_stale(self):
        self.assertEqual(sequence_delta(0, 0xFFFFFFFF), 1)
        self.assertEqual(sequence_delta(8, 8), 0)
        self.assertGreaterEqual(sequence_delta(7, 8), 0x80000000)

    def test_replay_loop_keeps_ros_sequence_monotonic_and_labels_recorded_identity(self):
        before_loop = make_scan()
        before_loop["seq"] = 71
        after_loop = make_scan()
        after_loop["seq"] = 1
        frame_before = prepare_replay_frame(before_loop, 9001, 70, 1, 1000)
        frame_after = prepare_replay_frame(after_loop, 9001, 71, 2, 2000)
        validate_scan(frame_before)
        validate_scan(frame_after)
        self.assertEqual(sequence_delta(frame_after["seq"], frame_before["seq"]), 1)
        self.assertEqual(frame_before["recorded_seq"], 71)
        self.assertEqual(frame_after["recorded_seq"], 1)
        self.assertEqual(frame_before["recorded_boot_id"], 123)
        self.assertEqual(frame_after["recorded_boot_id"], 123)
        self.assertEqual(frame_after["replay_pass"], 2)
        self.assertEqual(frame_after["capture_source"], "replay")

    def test_bridge_age_requires_shared_monotonic_clock_and_stale_limit(self):
        scan = make_scan()
        scan["bridge_received_monotonic_ns"] = 1_000_000_000
        self.assertEqual(bridge_frame_age_s(scan, 1_250_000_000), 0.25)
        self.assertEqual(require_fresh_bridge_frame(scan, 1_250_000_000, 1.0), 0.25)
        with self.assertRaises(ProtocolError):
            require_fresh_bridge_frame(scan, 2_500_000_000, 1.0)
        with self.assertRaises(ProtocolError):
            bridge_frame_age_s(scan, 999_000_000)
        del scan["bridge_received_monotonic_ns"]
        with self.assertRaises(ProtocolError):
            bridge_frame_age_s(scan, 1_250_000_000)


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.hello = {
            "type": "hello", "protocol": "lds02rr-usb.v1", "firmware": "0.4.0",
            "target_board": "S3_N16R8", "mac": "dcb4d91bc348",
            "lidar_model": "LDS02RR", "motor": "STOP", "rx_gpio": 16,
            "pwm_gpio": 15, "uart_baud": 115200, "scan_slots": 360,
            "range_unit": "mm", "angle_mapping": "driver_callback_degrees",
            "invalid_range_mm": 0,
        }
        self.status = {
            "type": "status", "protocol": "lds02rr-usb.v1",
            "target_board": "S3_N16R8", "motor": "STOP",
            "pwm_ready": True, "pwm_fault": False,
        }

    def test_start_requires_exact_board_pins_and_stopped_ready_motor(self):
        check_start_safety(self.hello, self.status)
        wrong = dict(self.hello, target_board="STICKS3")
        with self.assertRaises(ProtocolError):
            check_start_safety(wrong, self.status)
        wrong = dict(self.hello, rx_gpio=6)
        with self.assertRaises(ProtocolError):
            check_start_safety(wrong, self.status)
        wrong_status = dict(self.status, motor="RUN")
        with self.assertRaises(ProtocolError):
            check_start_safety(self.hello, wrong_status)
        wrong_status = dict(self.status, pwm_fault=True)
        with self.assertRaises(ProtocolError):
            check_start_safety(self.hello, wrong_status)


class QueueTests(unittest.TestCase):
    def test_slow_client_queue_is_bounded_and_drops_old_frames(self):
        fake = FakeSocket()
        client = ClientQueue(fake, ("local", 1))
        client.enqueue(b"first")
        self.assertTrue(fake.entered.wait(0.5))
        for value in range(6):
            client.enqueue(str(value).encode())
        self.assertLessEqual(len(client.queue), 2)
        self.assertGreaterEqual(client.dropped, 3)
        client.close()
        fake.release.set()


if __name__ == "__main__":
    unittest.main(verbosity=2)
