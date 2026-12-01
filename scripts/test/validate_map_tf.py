#!/usr/bin/env python3
"""Validate the map dimensions and the complete navigation TF chain."""

from __future__ import annotations

import argparse
import math
import sys
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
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


def map_dimension_failures(
    info,
    *,
    min_width_cells: int = 0,
    min_height_cells: int = 0,
    min_width_m: float | None = None,
    min_height_m: float | None = None,
) -> list[str]:
    """Report unmet map extents using cells and/or resolution-independent metres."""
    failures: list[str] = []
    if info.width < min_width_cells:
        failures.append(
            f'map width >= {min_width_cells} (got {info.width})'
        )
    if info.height < min_height_cells:
        failures.append(
            f'map height >= {min_height_cells} (got {info.height})'
        )
    if min_width_m is not None or min_height_m is not None:
        resolution = float(info.resolution)
        if not math.isfinite(resolution) or resolution <= 0.0:
            failures.append('map resolution > 0')
            return failures
        width_m = info.width * resolution
        height_m = info.height * resolution
        width_tolerance_m = info.width * abs(resolution) * (2.0 ** -24)
        height_tolerance_m = info.height * abs(resolution) * (2.0 ** -24)
        if (
            min_width_m is not None
            and width_m < min_width_m
            and min_width_m - width_m > width_tolerance_m
        ):
            failures.append(
                f'map width >= {min_width_m:.3f} m (got {width_m:.3f} m)'
            )
        if (
            min_height_m is not None
            and height_m < min_height_m
            and min_height_m - height_m > height_tolerance_m
        ):
            failures.append(
                f'map height >= {min_height_m:.3f} m (got {height_m:.3f} m)'
            )
    return failures


def map_quality_metrics(info, cells) -> dict[str, int]:
    """Count free, unknown, occupied and observed free/wall boundary cells."""
    if len(cells) != info.width * info.height:
        return {
            'free_cells': 0,
            'unknown_cells': 0,
            'occupied_cells': 0,
            'occupied_free_boundary_cells': 0,
        }
    free = sum(value == 0 for value in cells)
    occupied = sum(value >= 50 for value in cells)
    unknown = sum(value < 0 for value in cells)
    boundary = 0
    for row in range(info.height):
        for column in range(info.width):
            if cells[row * info.width + column] < 50:
                continue
            for neighbor_row, neighbor_column in (
                (row - 1, column), (row + 1, column),
                (row, column - 1), (row, column + 1),
            ):
                if (
                    0 <= neighbor_row < info.height
                    and 0 <= neighbor_column < info.width
                    and cells[neighbor_row * info.width + neighbor_column] == 0
                ):
                    boundary += 1
                    break
    return {
        'free_cells': free,
        'unknown_cells': unknown,
        'occupied_cells': occupied,
        'occupied_free_boundary_cells': boundary,
    }


def map_quality_failures(info, cells, *, origin, pose_xy) -> list[str]:
    """Reject empty observation maps and robot poses outside known free cells."""
    failures: list[str] = []
    if len(cells) != info.width * info.height:
        return ['occupancy data length does not match map dimensions']
    metrics = map_quality_metrics(info, cells)
    if metrics['free_cells'] == 0:
        failures.append('map has no known-free coverage')
    if metrics['occupied_free_boundary_cells'] == 0:
        failures.append('map has no observed occupied/free boundary')
    if pose_xy is None:
        failures.append('map -> base_footprint transform unavailable')
        return failures

    origin_x, origin_y, origin_yaw = origin
    dx, dy = pose_xy[0] - origin_x, pose_xy[1] - origin_y
    cosine, sine = math.cos(origin_yaw), math.sin(origin_yaw)
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    width_m = info.width * info.resolution
    height_m = info.height * info.resolution
    if not (0.0 <= local_x < width_m and 0.0 <= local_y < height_m):
        failures.append('robot pose lies outside map bounds')
        return failures
    column = math.floor(local_x / info.resolution)
    row = math.floor(local_y / info.resolution)
    if cells[row * info.width + column] != 0:
        failures.append('robot pose is not in a known-free map cell')
    return failures


class MapTfValidator(Node):
    """Collect the latched map and query all required transforms."""

    def __init__(self) -> None:
        super().__init__('map_tf_validator')
        self.map_info = None
        self.map_data = None
        self.map_origin = None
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
        self.map_data = tuple(message.data)
        origin = message.info.origin
        self.map_origin = (
            origin.position.x,
            origin.position.y,
            math.atan2(
                2.0 * (
                    origin.orientation.w * origin.orientation.z
                    + origin.orientation.x * origin.orientation.y
                ),
                1.0 - 2.0 * (
                    origin.orientation.y * origin.orientation.y
                    + origin.orientation.z * origin.orientation.z
                ),
            ),
        )

    def missing(
        self,
        min_width: int,
        min_height: int,
        min_width_m: float | None = None,
        min_height_m: float | None = None,
        require_map_quality: bool = False,
    ) -> list[str]:
        missing: list[str] = []
        if self.map_info is None:
            missing.append('/map data')
        else:
            missing.extend(map_dimension_failures(
                self.map_info,
                min_width_cells=min_width,
                min_height_cells=min_height,
                min_width_m=min_width_m,
                min_height_m=min_height_m,
            ))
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
        if require_map_quality:
            pose_xy = None
            if self.map_info is not None:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        'map', 'base_footprint', Time(),
                    )
                    pose_xy = (
                        transform.transform.translation.x,
                        transform.transform.translation.y,
                    )
                except Exception:
                    pass
            if self.map_info is not None and self.map_data is not None:
                missing.extend(map_quality_failures(
                    self.map_info,
                    self.map_data,
                    origin=self.map_origin,
                    pose_xy=pose_xy,
                ))
            elif '/map occupancy data' not in missing:
                missing.append('/map occupancy data')
        return missing


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument('--min-width', type=int, default=250)
    parser.add_argument('--min-height', type=int, default=250)
    parser.add_argument('--min-width-m', type=float)
    parser.add_argument('--min-height-m', type=float)
    parser.add_argument('--require-map-quality', action='store_true')
    parser.add_argument('--timeout', type=float, default=45.0)
    return parser.parse_args()


def main() -> int:
    options = parse_args()
    if (
        options.min_width < 0
        or options.min_height < 0
        or options.timeout <= 0
        or (
            options.min_width_m is not None
            and (not math.isfinite(options.min_width_m) or options.min_width_m <= 0.0)
        )
        or (
            options.min_height_m is not None
            and (not math.isfinite(options.min_height_m) or options.min_height_m <= 0.0)
        )
        or (options.min_width == 0 and options.min_width_m is None)
        or (options.min_height == 0 and options.min_height_m is None)
    ):
        print('map thresholds and timeout must be positive', file=sys.stderr)
        return 2

    rclpy.init()
    node = MapTfValidator()
    deadline = time.monotonic() + options.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            missing = node.missing(
                options.min_width, options.min_height,
                options.min_width_m, options.min_height_m,
                options.require_map_quality,
            )
            if not missing:
                info = node.map_info
                if options.require_map_quality:
                    metrics = map_quality_metrics(info, node.map_data)
                    transform = node.tf_buffer.lookup_transform(
                        'map', 'base_footprint', Time(),
                    )
                    pose = transform.transform.translation
                    print(
                        '[PASS] map observations: '
                        f'free={metrics["free_cells"]}, '
                        f'unknown={metrics["unknown_cells"]}, '
                        f'occupied={metrics["occupied_cells"]}, '
                        f'occupied_free_boundary='
                        f'{metrics["occupied_free_boundary_cells"]}, '
                        f'robot_map_xy=({pose.x:.3f}, {pose.y:.3f})',
                    )
                print(
                    '[PASS] map {}x{} cells at {:.3f} m/cell; TF chain complete'.format(
                        info.width,
                        info.height,
                        info.resolution,
                    )
                )
                return 0
        missing = node.missing(
            options.min_width, options.min_height,
            options.min_width_m, options.min_height_m,
            options.require_map_quality,
        )
        print('[FAIL] map/TF readiness timed out: ' + ', '.join(missing), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
