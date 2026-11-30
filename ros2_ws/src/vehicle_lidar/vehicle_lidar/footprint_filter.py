#!/usr/bin/env python3
"""Republish /scan_raw as /scan with returns inside the robot footprint removed.

The LiDAR sees the robot's own rear support bars. In the scan plane anything
inside the footprint rectangle is the robot itself (a real obstacle there would
already be a collision), so those rays become NaN. NaN, not inf: inf would tell
SLAM and the costmaps that the ray travelled to max range and clear real
obstacles hidden behind the bars.
"""

from __future__ import annotations

import math


def mask_footprint(
    ranges, angle_min: float, angle_increment: float,
    lidar_x: float, lidar_y: float, lidar_yaw: float,
    half_length: float, half_width: float, mirror_scan: bool = False,
    mirror_scan_left_right: bool = False,
) -> list[float]:
    """Return ranges with every finite return inside the base_link box set to NaN."""
    output = []
    for index, distance in enumerate(ranges):
        if math.isfinite(distance):
            angle = angle_min + index * angle_increment
            # Recover the input ray angle so the mask follows the mirrored scan.
            if mirror_scan_left_right:
                angle = -angle
            if mirror_scan:
                angle = math.pi - angle
            angle += lidar_yaw
            x = lidar_x + distance * math.cos(angle)
            y = lidar_y + distance * math.sin(angle)
            if abs(x) <= half_length and abs(y) <= half_width:
                distance = math.nan
        output.append(distance)
    return output


def footprint_parameters(robot_params_path: str, padding: float = 0.02) -> dict:
    """Read node parameters from a flat robot_params YAML profile."""
    import yaml

    with open(robot_params_path, encoding="utf-8") as stream:
        params = yaml.safe_load(stream)
    return {
        "lidar_x": float(params["lidar_offset_x"]),
        "lidar_y": float(params["lidar_offset_y"]),
        "lidar_yaw": float(params["lidar_offset_yaw"]),
        "half_length": float(params["footprint_half_length"]) + padding,
        "half_width": float(params["footprint_half_width"]) + padding,
    }


def measured_scan_time(
    current_stamp_ns: int,
    previous_stamp_ns: int | None,
) -> float | None:
    """Derive scan period from consecutive source timestamps when possible."""
    if previous_stamp_ns is None:
        return None
    elapsed_ns = current_stamp_ns - previous_stamp_ns
    if elapsed_ns <= 0:
        return None
    return elapsed_ns / 1_000_000_000.0


def main(args=None) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class FootprintFilter(Node):
        def __init__(self) -> None:
            super().__init__("scan_footprint_filter")
            names = ("lidar_x", "lidar_y", "lidar_yaw", "half_length", "half_width")
            for name in names:
                self.declare_parameter(name, 0.0)
            self.declare_parameter("mirror_scan", False)
            self.mirror_scan = self.get_parameter("mirror_scan").value
            self.declare_parameter("mirror_scan_left_right", False)
            self.mirror_scan_left_right = self.get_parameter("mirror_scan_left_right").value
            self.box = {name: float(self.get_parameter(name).value) for name in names}
            self.declare_parameter("derive_scan_time_from_stamp", False)
            self.derive_scan_time_from_stamp = bool(
                self.get_parameter("derive_scan_time_from_stamp").value
            )
            self._previous_scan_stamp_ns: int | None = None
            if self.box["half_length"] <= 0 or self.box["half_width"] <= 0:
                raise ValueError("half_length and half_width must be positive")
            self.publisher = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
            self.create_subscription(
                LaserScan, "/scan_raw", self._on_scan, qos_profile_sensor_data)
            self.get_logger().info(
                f"/scan_raw -> /scan, footprint box {self.box}; mirror_scan={self.mirror_scan}; "
                f"mirror_scan_left_right={self.mirror_scan_left_right}")

        def _on_scan(self, message: LaserScan) -> None:
            if self.derive_scan_time_from_stamp:
                stamp_ns = (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                )
                measured_period = measured_scan_time(
                    stamp_ns, self._previous_scan_stamp_ns,
                )
                self._previous_scan_stamp_ns = stamp_ns
                if (
                    not math.isfinite(message.scan_time)
                    or message.scan_time <= 0.0
                ):
                    if measured_period is None:
                        return
                    message.scan_time = measured_period
            message.ranges = mask_footprint(
                message.ranges, message.angle_min, message.angle_increment,
                **self.box, mirror_scan=self.mirror_scan,
                mirror_scan_left_right=self.mirror_scan_left_right)
            self.publisher.publish(message)

    rclpy.init(args=args)
    node = FootprintFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
