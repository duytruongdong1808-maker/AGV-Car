#!/usr/bin/env python3
"""Validate the map dimensions and the complete navigation TF chain."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


REQUIRED_TRANSFORMS = (
    ('map', 'odom'),
    ('odom', 'base_footprint'),
    ('base_footprint', 'base_link'),
    ('base_footprint', 'lidar_link'),
)


class MapTfValidator(Node):
    """Collect the latched map and query all required transforms."""

    def __init__(self) -> None:
        super().__init__('map_tf_validator')
        self.map_info = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid,
            '/map',
            self._map_callback,
            map_qos,
        )

    def _map_callback(self, message: OccupancyGrid) -> None:
        self.map_info = message.info

    def missing(self, min_width: int, min_height: int) -> list[str]:
        missing: list[str] = []
        if self.map_info is None:
            missing.append('/map data')
        else:
            if self.map_info.width < min_width:
                missing.append(f'map width >= {min_width} (got {self.map_info.width})')
            if self.map_info.height < min_height:
                missing.append(
                    f'map height >= {min_height} (got {self.map_info.height})'
                )
        for target, source in REQUIRED_TRANSFORMS:
            try:
                available = self.tf_buffer.can_transform(
                    target,
                    source,
                    Time(),
                    timeout=Duration(seconds=0.05),
                )
            except Exception:  # TF can be unavailable while a node starts.
                available = False
            if not available:
                missing.append(f'TF {target} -> {source}')
        return missing


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument('--min-width', type=int, default=250)
    parser.add_argument('--min-height', type=int, default=250)
    parser.add_argument('--timeout', type=float, default=45.0)
    return parser.parse_args()


def main() -> int:
    options = parse_args()
    if options.min_width <= 0 or options.min_height <= 0 or options.timeout <= 0:
        print('map thresholds and timeout must be positive', file=sys.stderr)
        return 2

    rclpy.init()
    node = MapTfValidator()
    deadline = time.monotonic() + options.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            missing = node.missing(options.min_width, options.min_height)
            if not missing:
                info = node.map_info
                print(
                    '[PASS] map {}x{} cells at {:.3f} m/cell; TF chain complete'.format(
                        info.width,
                        info.height,
                        info.resolution,
                    )
                )
                return 0
        missing = node.missing(options.min_width, options.min_height)
        print('[FAIL] map/TF readiness timed out: ' + ', '.join(missing), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
