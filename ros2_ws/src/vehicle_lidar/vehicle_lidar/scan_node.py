#!/usr/bin/env python3
"""Publish LDS02RR bridge frames as sensor_msgs/msg/LaserScan on /scan."""

from __future__ import annotations

import math
import socket
import time

from .protocol import (
    JsonLineBuffer,
    ProtocolError,
    decode_console_line,
    estimate_acquisition_stamp,
    ranges_to_meters,
    require_fresh_bridge_frame,
    sequence_delta,
    validate_scan,
)


def laser_scan_fields(
    scan: dict,
    *,
    now_sec: int,
    now_nanosec: int,
    bridge_age_s: float,
    frame_id: str,
    mirror_scan: bool,
    mirror_scan_left_right: bool,
    range_min_m: float,
    range_max_m: float,
    latency_compensation_s: float,
) -> dict:
    """Build validated ROS-independent LaserScan fields for either transport."""
    validate_scan(scan)
    if not math.isfinite(bridge_age_s) or bridge_age_s < 0.0:
        raise ProtocolError("scan receive age must be finite and non-negative")
    ranges = ranges_to_meters(scan["ranges_mm"], range_min_m, range_max_m)
    intensities = [float(value) for value in scan["quality"]]
    if mirror_scan or mirror_scan_left_right:
        # Reflect around the requested axis. Two reflections rotate by 180 degrees.
        zero_bin = 180 if mirror_scan else 0
        step = 1 if mirror_scan and mirror_scan_left_right else -1
        indices = [(zero_bin + step * index) % 360 for index in range(360)]
        ranges = [ranges[index] for index in indices]
        intensities = [intensities[index] for index in indices]
    stamp_sec, stamp_nanosec = estimate_acquisition_stamp(
        now_sec,
        now_nanosec,
        scan["scan_time_us"] + round(bridge_age_s * 1_000_000),
        latency_compensation_s,
    )
    return {
        "stamp_sec": stamp_sec,
        "stamp_nanosec": stamp_nanosec,
        "frame_id": frame_id,
        "angle_min": 0.0,
        "angle_increment": math.pi / 180.0,
        "angle_max": math.radians(359.0),
        "time_increment": 0.0,
        "scan_time": scan["scan_time_us"] / 1_000_000.0,
        "range_min": range_min_m,
        "range_max": range_max_m,
        "ranges": ranges,
        "intensities": intensities,
    }


def main(args=None) -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
    except ImportError as error:
        raise SystemExit(
            "rclpy/sensor_msgs not found. Run this node inside Ubuntu/WSL "
            "after sourcing /opt/ros/jazzy/setup.bash."
        ) from error

    class LidarScanNode(Node):
        def __init__(self) -> None:
            super().__init__("lds02rr_scan_node")
            self.declare_parameter("host", "127.0.0.1")
            self.declare_parameter("port", 8769)
            self.declare_parameter("frame_id", "lidar_link")
            self.declare_parameter("mirror_scan", False)
            self.declare_parameter("mirror_scan_left_right", False)
            self.declare_parameter("range_min_m", 0.0)
            self.declare_parameter("range_max_m", 16.383)
            self.declare_parameter("latency_compensation_s", 0.0)
            self.declare_parameter("reconnect_initial_s", 0.5)
            self.declare_parameter("reconnect_max_s", 5.0)
            self.declare_parameter("log_every_scans", 5)
            self.declare_parameter("max_frame_age_s", 1.0)

            self.host = str(self.get_parameter("host").value)
            self.port = int(self.get_parameter("port").value)
            self.frame_id = str(self.get_parameter("frame_id").value)
            self.mirror_scan = self.get_parameter("mirror_scan").value
            self.mirror_scan_left_right = self.get_parameter("mirror_scan_left_right").value
            self.range_min = float(self.get_parameter("range_min_m").value)
            self.range_max = float(self.get_parameter("range_max_m").value)
            self.latency = float(self.get_parameter("latency_compensation_s").value)
            self.reconnect_initial = float(self.get_parameter("reconnect_initial_s").value)
            self.reconnect_max = float(self.get_parameter("reconnect_max_s").value)
            self.log_every = max(1, int(self.get_parameter("log_every_scans").value))
            self.max_frame_age = float(self.get_parameter("max_frame_age_s").value)
            if self.range_min < 0 or self.range_max <= self.range_min:
                raise ValueError("range_max_m must exceed non-negative range_min_m")
            if self.reconnect_initial <= 0 or self.reconnect_max < self.reconnect_initial:
                raise ValueError("Invalid reconnect backoff parameters")
            if not math.isfinite(self.latency) or self.latency < 0:
                raise ValueError("latency_compensation_s must be finite and non-negative")
            if not math.isfinite(self.max_frame_age) or self.max_frame_age <= 0:
                raise ValueError("max_frame_age_s must be finite and positive")

            self.publisher = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
            self.timer = self.create_timer(0.02, self._poll)
            self.sock: socket.socket | None = None
            self.lines = JsonLineBuffer()
            self.next_connect_at = 0.0
            self.backoff = self.reconnect_initial
            self.last_boot_id: int | None = None
            self.last_seq: int | None = None
            self.published = 0
            self.get_logger().info(
                f"/scan from TCP {self.host}:{self.port}; frame_id={self.frame_id}; "
                f"mirror_scan={self.mirror_scan}; "
                f"mirror_scan_left_right={self.mirror_scan_left_right}; "
                "TCP client only, no Android USB access"
            )

        def _disconnect(self, reason: str) -> None:
            if self.sock is not None:
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None
            self.lines = JsonLineBuffer()
            self.last_boot_id = None
            self.last_seq = None
            self.next_connect_at = time.monotonic() + self.backoff
            self.backoff = min(self.backoff * 2.0, self.reconnect_max)
            self.get_logger().warning(f"LiDAR TCP disconnected: {reason}; retrying")

        def _connect(self) -> None:
            if self.sock is not None or time.monotonic() < self.next_connect_at:
                return
            try:
                sock = socket.create_connection((self.host, self.port), timeout=0.5)
                sock.settimeout(0.001)
                self.sock = sock
                self.lines = JsonLineBuffer()
                self.backoff = self.reconnect_initial
                self.get_logger().info(f"Connected to LiDAR bridge {self.host}:{self.port}")
            except OSError as error:
                self.next_connect_at = time.monotonic() + self.backoff
                self.backoff = min(self.backoff * 2.0, self.reconnect_max)

        def _poll(self) -> None:
            self._connect()
            if self.sock is None:
                return
            latest_scan = None
            scanned = 0
            received_bytes = 0
            disconnected = False
            try:
                # Drain a bounded batch and publish only its newest frame. This
                # prevents a slow ROS executor from replaying stale TCP backlog.
                while received_bytes < 65536:
                    try:
                        data = self.sock.recv(8192)
                    except socket.timeout:
                        break
                    if not data:
                        disconnected = True
                        break
                    received_bytes += len(data)
                    for line in self.lines.feed(data):
                        try:
                            message = decode_console_line(line)
                            if message is None or message.get("type") != "scan":
                                continue
                            scan = validate_scan(message)
                            require_fresh_bridge_frame(
                                scan, time.monotonic_ns(), self.max_frame_age
                            )
                            if (latest_scan is None or
                                    scan["bridge_received_monotonic_ns"] >
                                    latest_scan["bridge_received_monotonic_ns"]):
                                latest_scan = scan
                            scanned += 1
                        except (ProtocolError, KeyError) as error:
                            self.get_logger().warning(f"Rejected bridge record: {error}")
            except socket.timeout:
                pass
            except (OSError, ProtocolError) as error:
                self._disconnect(str(error))
                return
            if latest_scan is not None:
                if scanned > 1:
                    self.get_logger().warning(
                        f"Drained {scanned - 1} older scan(s); publishing latest only"
                    )
                try:
                    require_fresh_bridge_frame(
                        latest_scan, time.monotonic_ns(), self.max_frame_age
                    )
                    self._publish_scan(latest_scan)
                except ProtocolError as error:
                    self.get_logger().warning(f"Rejected stale/timing-invalid scan: {error}")
            if disconnected:
                self._disconnect("bridge closed the TCP connection")

        def _publish_scan(self, scan: dict) -> None:
            bridge_age = require_fresh_bridge_frame(
                scan, time.monotonic_ns(), self.max_frame_age
            )
            boot_id = scan["boot_id"]
            seq = scan["seq"]
            if self.last_boot_id != boot_id:
                if self.last_boot_id is not None:
                    self.get_logger().info(f"Firmware session changed to boot_id={boot_id}")
                self.last_boot_id = boot_id
                self.last_seq = None
            if self.last_seq is not None:
                delta = sequence_delta(seq, self.last_seq)
                if delta == 0 or delta >= 0x80000000:
                    self.get_logger().warning(f"Rejected stale/duplicate scan seq={seq}")
                    return
                if delta > 1:
                    self.get_logger().warning(f"Bridge scan gap: {delta - 1} sequence(s) missed")
            self.last_seq = seq

            now = self.get_clock().now().to_msg()
            fields = laser_scan_fields(
                scan,
                now_sec=now.sec,
                now_nanosec=now.nanosec,
                bridge_age_s=bridge_age,
                frame_id=self.frame_id,
                mirror_scan=self.mirror_scan,
                mirror_scan_left_right=self.mirror_scan_left_right,
                range_min_m=self.range_min,
                range_max_m=self.range_max,
                latency_compensation_s=self.latency,
            )
            message = LaserScan()
            message.header.stamp.sec = fields["stamp_sec"]
            message.header.stamp.nanosec = fields["stamp_nanosec"]
            message.header.frame_id = fields["frame_id"]
            message.angle_min = fields["angle_min"]
            message.angle_increment = fields["angle_increment"]
            message.angle_max = fields["angle_max"]
            message.time_increment = fields["time_increment"]
            message.scan_time = fields["scan_time"]
            message.range_min = fields["range_min"]
            message.range_max = fields["range_max"]
            message.ranges = fields["ranges"]
            message.intensities = fields["intensities"]
            self.publisher.publish(message)
            self.published += 1
            if self.published % self.log_every == 0:
                self.get_logger().info(
                    f"/scan seq={seq} valid={scan['valid_points']}/360 "
                    f"invalid={scan['invalid_points']} missing={scan['missing_points']} "
                    f"rate={scan['scan_hz']:.3f}Hz coverage={scan['coverage']:.1%}"
                )

        def close(self) -> None:
            if self.sock is not None:
                try:
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None

    rclpy.init(args=args)
    node = LidarScanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
