#!/usr/bin/env python3
"""Check that /scan_raw sees the ORC K2 rear support bars and /scan does not.

Start the stationary robot with:
  ros2 launch vehicle_bringup drivetrain.launch.py headless:=true rviz:=false
Then run:
  python3 scripts/test/validate_lidar_self_scan.py --ros-args -p use_sim_time:=true

Keep external obstacles at least 0.30 m from the front scan plane. The node
honours use_sim_time; its startup timeout uses wall time even if /clock stops.
"""

from __future__ import annotations

import argparse
import math
import sys
import time


def check_scan(scan) -> list[str]:
    """Print ten-degree bins and return failed scan-plane checks."""
    # LaserScan angles are float32. Round sub-millidegree noise so the nominal
    # +/-90, +/-109 and +/-160 degree boundary rays remain inclusive.
    rays = [
        (((round(math.degrees(scan.angle_min + i * scan.angle_increment), 3)
           + 180) % 360) - 180, distance)
        for i, distance in enumerate(scan.ranges)
    ]
    valid = [
        (angle, distance) for angle, distance in rays
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
    ]
    # A float32 LaserScan stores exactly 0.06 m slightly below Python's 0.06.
    near_min = 0.06 - 1e-8
    for start in range(-180, 180, 10):
        distances = [r for angle, r in valid if start <= angle < start + 10]
        near = sum(near_min <= r <= 0.25 for r in distances)
        minimum = f'{min(distances):.3f} m' if distances else 'none'
        print(
            f'[{start:+4d}, {start + 10:+4d}) deg: '
            f'valid={len(distances):2d} near(0.06..0.25)={near:2d} min={minimum}'
        )

    failures = []
    if scan.header.frame_id != 'lidar_link':
        failures.append(f'expected lidar_link frame, got {scan.header.frame_id!r}')
    front_hits = sum(-90 <= angle <= 90 and r < 0.30 for angle, r in valid)
    if front_hits:
        failures.append(f'front [-90, 90] has {front_hits} ray(s) below 0.30 m')
    for low, high in ((109, 160), (-160, -109)):
        hits = sum(low <= angle <= high and near_min <= r <= 0.25 for angle, r in valid)
        if hits < 15:
            failures.append(f'rear [{low}, {high}] has {hits} close rays; need >= 15')
    return failures


def check_filtered(scan) -> list[str]:
    """Return failures if the footprint filter left any rear bar return."""
    hits = sum(
        math.isfinite(r) and r <= 0.25
        and 109 <= abs(((math.degrees(scan.angle_min + i * scan.angle_increment)
                         + 180) % 360) - 180) <= 160
        for i, r in enumerate(scan.ranges)
    )
    return [f'filtered /scan still has {hits} rear bar ray(s)'] if hits else []


def main() -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import LaserScan

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30.0)
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(options.timeout) or options.timeout <= 0:
        parser.error('--timeout must be positive and finite')

    rclpy.init()
    node = Node('lidar_self_scan_validator')
    received = {}

    for topic in ('/scan_raw', '/scan'):
        node.create_subscription(
            LaserScan, topic,
            lambda message, topic=topic: received.setdefault(topic, message),
            qos_profile_sensor_data)
    deadline = time.monotonic() + options.timeout
    try:
        while rclpy.ok() and len(received) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        missing = {'/scan_raw', '/scan'} - received.keys()
        if missing:
            print(f'[FAIL] timed out waiting for {sorted(missing)}', file=sys.stderr)
            return 1
        failures = check_scan(received['/scan_raw']) + check_filtered(received['/scan'])
        if failures:
            for failure in failures:
                print('[FAIL] ' + failure, file=sys.stderr)
            return 1
        print('[PASS] raw scan sees both rear supports; filtered /scan has none')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
