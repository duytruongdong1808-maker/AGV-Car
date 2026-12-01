#!/usr/bin/env python3
# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""End-to-end acceptance for gateway-owned frontier exploration in Gazebo."""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
import csv
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

SCRIPT_DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIRECTORY))
from validate_nav_goal import (  # noqa: E402
    _load_world_geometry,
    NavigationAcceptance,
    quaternion_yaw,
)

import yaml  # noqa: E402

MAX_ALIGNMENT_AGE_NS = 1_000_000_000


def summarize_grid(width: int, height: int, resolution: float, cells) -> dict[str, Any]:
    """Return measurable map coverage values without estimating room area."""
    if (
        isinstance(width, bool)
        or isinstance(height, bool)
        or width <= 0
        or height <= 0
        or not math.isfinite(resolution)
        or resolution <= 0.0
        or len(cells) != width * height
    ):
        raise ValueError('occupancy grid metadata is invalid')
    known = sum(value >= 0 for value in cells)
    free = sum(value == 0 for value in cells)
    occupied = sum(value >= 50 for value in cells)
    return {
        'width': width,
        'height': height,
        'resolution_m': resolution,
        'known_cells': known,
        'free_cells': free,
        'occupied_cells': occupied,
        'known_area_m2': known * resolution * resolution,
    }


def summarize_scan(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    scan_time: float,
) -> dict[str, Any]:
    """Report valid LaserScan returns overall and in eight angular sectors."""
    sector_names = (
        'front', 'front_left', 'left', 'rear_left',
        'rear', 'rear_right', 'right', 'front_right',
    )
    sectors = [0] * len(sector_names)
    valid = []
    nan_count = 0
    infinite_count = 0
    for index, distance in enumerate(ranges):
        if math.isnan(distance):
            nan_count += 1
            continue
        if math.isinf(distance):
            infinite_count += 1
            continue
        if range_min <= distance <= range_max:
            angle = (angle_min + index * angle_increment) % (2.0 * math.pi)
            half_sector = math.pi / len(sectors)
            sector = int(
                ((angle + half_sector) % (2.0 * math.pi)) / (2.0 * half_sector)
            )
            sectors[sector] += 1
            valid.append(distance)
    return {
        'sample_count': len(ranges),
        'valid_count': len(valid),
        'nan_count': nan_count,
        'infinite_count': infinite_count,
        'range_min_m': range_min,
        'range_max_m': range_max,
        'scan_time_s': scan_time,
        'angle_min_rad': angle_min,
        'angle_increment_rad': angle_increment,
        'valid_per_sector': dict(zip(sector_names, sectors)),
        'valid_range_min_m': min(valid) if valid else None,
        'valid_range_max_m': max(valid) if valid else None,
    }


def scan_subscription_qos():
    """Use ROS 2's best-effort QoS profile for sensor scan publishers."""
    from rclpy.qos import qos_profile_sensor_data

    return qos_profile_sensor_data


def scan_pair_diagnostics(
    raw_ranges,
    filtered_ranges,
    range_min: float,
    range_max: float,
) -> dict[str, int]:
    """Count finite raw returns removed by the self-filter without changing them."""
    if len(raw_ranges) != len(filtered_ranges):
        raise ValueError('raw and filtered scans have different ray counts')
    raw_valid = [
        math.isfinite(value) and range_min <= value <= range_max
        for value in raw_ranges
    ]
    filtered_valid = [
        math.isfinite(value) and range_min <= value <= range_max
        for value in filtered_ranges
    ]
    return {
        'raw_valid_count': sum(raw_valid),
        'filtered_valid_count': sum(filtered_valid),
        'finite_to_nan_count': sum(
            raw_valid[index] and math.isnan(filtered_ranges[index])
            for index in range(len(raw_ranges))
        ),
        'finite_to_infinite_count': sum(
            raw_valid[index] and math.isinf(filtered_ranges[index])
            for index in range(len(raw_ranges))
        ),
    }


def scan_pair_svg(raw_message, filtered_message, title: str) -> str:
    """Render paired raw/filtered LaserScan returns as a dependency-free SVG."""
    width = 640
    center = width / 2.0
    radius_px = 270.0
    range_max = float(raw_message.range_max)
    scale = radius_px / range_max
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" '
        f'height="{width}" viewBox="0 0 {width} {width}">',
        '<rect width="100%" height="100%" fill="#101820"/>',
        f'<text x="20" y="25" fill="#f2f5f7" font-family="sans-serif" '
        f'font-size="15">{title}</text>',
    ]
    for metres in range(1, math.ceil(range_max)):
        circle_radius = metres * scale
        parts.append(
            f'<circle cx="{center}" cy="{center}" r="{circle_radius:.1f}" '
            'fill="none" stroke="#50616c" stroke-width="1"/>'
        )
        parts.append(
            f'<text x="{center + 4:.1f}" y="{center - circle_radius + 13:.1f}" '
            'fill="#b8c4cb" font-family="sans-serif" font-size="10">'
            f'{metres} m</text>'
        )
    parts.extend((
        f'<line x1="{center}" y1="{center-radius_px}" '
        f'x2="{center}" y2="{center+radius_px}" stroke="#50616c"/>',
        f'<line x1="{center-radius_px}" y1="{center}" '
        f'x2="{center+radius_px}" y2="{center}" stroke="#50616c"/>',
    ))

    for index, (raw_value, filtered_value) in enumerate(zip(
        raw_message.ranges, filtered_message.ranges,
    )):
        angle = raw_message.angle_min + index * raw_message.angle_increment
        raw_valid = (
            math.isfinite(raw_value)
            and raw_message.range_min <= raw_value <= raw_message.range_max
        )
        filtered_valid = (
            math.isfinite(filtered_value)
            and filtered_message.range_min <= filtered_value <= filtered_message.range_max
        )
        if raw_valid:
            x = center + math.cos(angle) * raw_value * scale
            y = center - math.sin(angle) * raw_value * scale
            color = '#ff8a65' if math.isnan(filtered_value) else '#73a9ff'
            parts.append(
                f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.1" fill="{color}"/>'
            )
        if filtered_valid:
            x = center + math.cos(angle) * filtered_value * scale
            y = center - math.sin(angle) * filtered_value * scale
            parts.append(
                f'<circle cx="{x:.2f}" cy="{y:.2f}" r="1.3" fill="#69e39b"/>'
            )

    parts.extend((
        '<circle cx="40" cy="600" r="4" fill="#73a9ff"/><text x="50" y="604" '
        'fill="#f2f5f7" font-family="sans-serif" font-size="12">raw finite</text>',
        '<circle cx="150" cy="600" r="4" fill="#69e39b"/><text x="160" y="604" '
        'fill="#f2f5f7" font-family="sans-serif" font-size="12">filtered finite</text>',
        '<circle cx="285" cy="600" r="4" fill="#ff8a65"/><text x="295" y="604" '
        'fill="#f2f5f7" font-family="sans-serif" font-size="12">raw finite → filtered NaN</text>',
        '</svg>',
    ))
    return '\n'.join(parts)


def unexpected_terminal_state(
    state: str,
    distinct_goal_count: int,
    *,
    stop_requested: bool = False,
) -> str | None:
    """Fail on an unexpected terminal session, regardless of goal count."""
    if state not in {'blocked', 'completed', 'failed', 'stopped'}:
        return None
    if state == 'stopped' and stop_requested:
        return None
    return (
        f'exploration entered {state} before the acceptance harness requested '
        f'Stop (distinct_goals={distinct_goal_count})'
    )


def should_request_acceptance_stop(
    *,
    distinct_goal_count: int,
    successful_goal_count: int,
    current_goal_active: bool,
    hidden_region_growth: dict[str, Any] | None,
) -> bool:
    """Require observed partition coverage before the deliberate Stop test."""
    if (
        distinct_goal_count < 2
        or successful_goal_count < 1
        or not current_goal_active
        or not isinstance(hidden_region_growth, dict)
    ):
        return False
    minimum = hidden_region_growth.get('minimum_samples_required')
    initial_unknown = hidden_region_growth.get('initial_unknown_samples')
    newly_free = hidden_region_growth.get('newly_free_samples')
    return (
        isinstance(minimum, int)
        and minimum > 0
        and isinstance(initial_unknown, int)
        and isinstance(newly_free, int)
        and initial_unknown >= minimum
        and newly_free >= minimum
        and hidden_region_growth.get('passed') is True
    )


def world_cell_value(grid: dict[str, Any], x: float, y: float) -> int | None:
    """Look up a world pose in a rotated OccupancyGrid origin."""
    cell = world_to_grid_cell(grid, x, y)
    if cell is None:
        return None
    column, row = cell
    return grid['cells'][row * grid['width'] + column]


def world_to_grid_cell(
    grid: dict[str, Any], x: float, y: float,
) -> tuple[int, int] | None:
    """Convert world coordinates to a cell using the OccupancyGrid origin yaw."""
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    dx, dy = x - grid['origin_x'], y - grid['origin_y']
    cosine, sine = math.cos(grid['origin_yaw']), math.sin(grid['origin_yaw'])
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    column = math.floor(local_x / grid['resolution_m'])
    row = math.floor(local_y / grid['resolution_m'])
    if column < 0 or row < 0 or column >= grid['width'] or row >= grid['height']:
        return None
    return column, row


def hidden_region_sample_points() -> tuple[tuple[float, float], ...]:
    """Return fixed 0.10 m world samples east of the north-room partition."""
    # In frontier_exploration.sdf, x=4 is a fixed partition from y=1 to 4.5 m
    # with a doorway above it. This floor region is hidden from the spawn pose
    # behind that wall, but reachable through the doorway and clear of fixtures.
    return tuple(
        (column / 10.0, row / 10.0)
        for column in range(44, 66)
        for row in range(46, 51)
    )


def hidden_region_map_values(
    grid: dict[str, Any] | None,
    map_world_transform: tuple[float, float, float] | None,
) -> tuple[int | None, ...]:
    """Sample the predeclared world region through the current map geometry."""
    if grid is None or map_world_transform is None:
        return tuple(None for _ in hidden_region_sample_points())
    return tuple(
        world_cell_value(
            grid,
            *world_to_map_xy(point, map_world_transform),
        )
        for point in hidden_region_sample_points()
    )


def hidden_region_free_growth(
    initial_values: tuple[int | None, ...],
    observations: list[tuple[int | None, ...]],
    *,
    minimum_samples: int = 20,
) -> dict[str, int | bool]:
    """Count initially unknown fixed-region samples later observed as free."""
    if any(len(values) != len(initial_values) for values in observations):
        raise ValueError('hidden-region observations have inconsistent sample counts')
    initially_unknown = tuple(
        index for index, value in enumerate(initial_values)
        if value is None or value < 0
    )
    newly_free = max((
        sum(values[index] == 0 for index in initially_unknown)
        for values in observations
    ), default=0)
    return {
        'initial_unknown_samples': len(initially_unknown),
        'newly_free_samples': newly_free,
        'minimum_samples_required': minimum_samples,
        'passed': (
            len(initially_unknown) >= minimum_samples
            and newly_free >= minimum_samples
        ),
    }


def pose_map_diagnostics(
    grid: dict[str, Any], pose_xy: tuple[float, float] | None,
) -> dict[str, Any]:
    """Summarize the pose cell, map-edge distance, and nearest blocked cell."""
    geometry = {
        key: grid.get(key)
        for key in (
            'width', 'height', 'resolution_m', 'origin_x', 'origin_y', 'origin_yaw',
        )
    }
    if (
        pose_xy is None
        or len(pose_xy) != 2
        or not all(math.isfinite(float(value)) for value in pose_xy)
    ):
        return {'pose_xy_m': pose_xy, 'map': geometry, 'cell_value': None}

    x, y = (float(value) for value in pose_xy)
    dx, dy = x - grid['origin_x'], y - grid['origin_y']
    cosine, sine = math.cos(grid['origin_yaw']), math.sin(grid['origin_yaw'])
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    resolution = grid['resolution_m']
    column = math.floor(local_x / resolution)
    row = math.floor(local_y / resolution)
    in_bounds = 0 <= column < grid['width'] and 0 <= row < grid['height']
    cell_value = grid['cells'][row * grid['width'] + column] if in_bounds else None
    edge_clearance = None
    conservative_cell_clearance = None
    nearest_blocked_center = None
    neighborhood_cells = None
    local_map_window = None
    if in_bounds:
        edge_clearance = min(
            (column + 0.5) * resolution,
            (grid['width'] - column - 0.5) * resolution,
            (row + 0.5) * resolution,
            (grid['height'] - row - 0.5) * resolution,
        )
        blocked_distances = []
        blocked_steps = []
        for index, value in enumerate(grid['cells']):
            if value == 0:
                continue
            blocked_row, blocked_column = divmod(index, grid['width'])
            blocked_steps.append(max(
                abs(column - blocked_column), abs(row - blocked_row),
            ))
            center_x = (blocked_column + 0.5) * resolution
            center_y = (blocked_row + 0.5) * resolution
            center_world_x = (
                grid['origin_x'] + cosine * center_x - sine * center_y
            )
            center_world_y = (
                grid['origin_y'] + sine * center_x + cosine * center_y
            )
            blocked_distances.append(
                math.hypot(x - center_world_x, y - center_world_y)
            )
        if blocked_distances:
            nearest_blocked_center = min(blocked_distances)
            conservative_cell_clearance = (
                min(blocked_steps) * resolution
                - math.sqrt(2.0) * 0.5 * resolution
            )
        neighborhood_cells = [
            [
                grid['cells'][neighbor_row * grid['width'] + neighbor_column]
                if 0 <= neighbor_column < grid['width']
                and 0 <= neighbor_row < grid['height'] else None
                for neighbor_column in range(column - 2, column + 3)
            ]
            for neighbor_row in range(row - 2, row + 3)
        ]
        radius_cells = math.ceil(1.0 / resolution)
        column_min = max(0, column - radius_cells)
        column_max = min(grid['width'], column + radius_cells + 1)
        row_min = max(0, row - radius_cells)
        row_max = min(grid['height'], row + radius_cells + 1)

        def cell_code(value: int) -> str:
            if value < 0:
                return '?'
            if value == 0:
                return '.'
            return '#' if value >= 50 else '+'

        local_map_window = {
            'column_range': [column_min, column_max],
            'row_range': [row_min, row_max],
            'codes': {
                '?': 'unknown', '.': 'free', '#': 'occupied',
                '+': 'inflated/uncertain',
            },
            'rows_y_descending': [
                ''.join(
                    cell_code(grid['cells'][window_row * grid['width'] + window_column])
                    for window_column in range(column_min, column_max)
                )
                for window_row in range(row_max - 1, row_min - 1, -1)
            ],
        }
    return {
        'pose_xy_m': [round(x, 3), round(y, 3)],
        'map': geometry,
        'cell': [column, row] if in_bounds else None,
        'cell_value': cell_value,
        'edge_clearance_m': (
            round(edge_clearance, 3) if edge_clearance is not None else None
        ),
        'conservative_cell_clearance_m': (
            round(conservative_cell_clearance, 3)
            if conservative_cell_clearance is not None else None
        ),
        'nearest_nonfree_cell_center_m': (
            round(nearest_blocked_center, 3)
            if nearest_blocked_center is not None else None
        ),
        'neighborhood_cells_5x5': neighborhood_cells,
        'local_map_window_1m': local_map_window,
    }


def distinct_goal(points: list[dict[str, float]], candidate: dict[str, float]) -> bool:
    """Return whether candidate is spatially distinct from recorded goals."""
    return all(
        math.hypot(candidate['x'] - point['x'], candidate['y'] - point['y']) > 0.25
        for point in points
    )


def map_goal_world_error(
    goal_xy: tuple[float, float],
    *,
    map_world_transform: tuple[float, float, float],
    world_xy: tuple[float, float],
) -> tuple[float, tuple[float, float]]:
    """Compare a map-frame goal with world ground truth using a frozen anchor."""
    translation_x, translation_y, yaw_delta = map_world_transform
    cosine, sine = math.cos(yaw_delta), math.sin(yaw_delta)
    goal_world_xy = (
        translation_x + cosine * goal_xy[0] - sine * goal_xy[1],
        translation_y + sine * goal_xy[0] + cosine * goal_xy[1],
    )
    return math.dist(goal_world_xy, world_xy), goal_world_xy


def world_to_map_xy(
    world_xy: tuple[float, float],
    map_world_transform: tuple[float, float, float],
) -> tuple[float, float]:
    """Project a world-frame point into map coordinates using a frozen anchor."""
    translation_x, translation_y, yaw_delta = map_world_transform
    dx, dy = world_xy[0] - translation_x, world_xy[1] - translation_y
    cosine, sine = math.cos(yaw_delta), math.sin(yaw_delta)
    return cosine * dx + sine * dy, -sine * dx + cosine * dy


def map_world_transform_from_pose_pair(
    *,
    map_pose: tuple[float, float, float],
    world_pose: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Anchor map to world from a stationary, exact-stamp robot pose pair."""
    map_x, map_y, map_yaw = map_pose
    world_x, world_y, world_yaw = world_pose
    yaw_delta = world_yaw - map_yaw
    cosine, sine = math.cos(yaw_delta), math.sin(yaw_delta)
    return (
        world_x - cosine * map_x + sine * map_y,
        world_y - sine * map_x - cosine * map_y,
        yaw_delta,
    )


def known_free_path(grid: dict[str, Any], start_xy, goal_xy) -> bool:
    """Check 4-connected occupancy-grid reachability through known-free cells."""
    start = world_to_grid_cell(grid, *start_xy)
    goal = world_to_grid_cell(grid, *goal_xy)
    if start is None or goal is None:
        return False
    width, height = grid['width'], grid['height']
    cells = grid['cells']
    if cells[start[1] * width + start[0]] != 0:
        return False
    if cells[goal[1] * width + goal[0]] != 0:
        return False
    queue = [start]
    visited = {start}
    while queue:
        column, row = queue.pop()
        if (column, row) == goal:
            return True
        for neighbor in (
            (column - 1, row), (column + 1, row),
            (column, row - 1), (column, row + 1),
        ):
            x, y = neighbor
            if not (0 <= x < width and 0 <= y < height):
                continue
            index = y * width + x
            if neighbor not in visited and cells[index] == 0:
                visited.add(neighbor)
                queue.append(neighbor)
    return False


def validate_goal_dispatch(
    grid: dict[str, Any] | None,
    robot_map_xy: tuple[float, float] | None,
    goal_map_xy: tuple[float, float],
) -> bool:
    """Check goal and known-free connectivity on the map captured at dispatch."""
    if grid is None or robot_map_xy is None:
        return False
    try:
        return (
            world_cell_value(grid, *goal_map_xy) == 0
            and known_free_path(grid, robot_map_xy, goal_map_xy)
        )
    except (KeyError, TypeError, ValueError, ZeroDivisionError):
        return False


def validate_global_path(
    grid: dict[str, Any],
    *,
    frame_id: str,
    path_xy: tuple[tuple[float, float], ...],
    goal_map_xy: tuple[float, float],
) -> bool:
    """Require the published Nav2 path to stay in known map-free cells."""
    try:
        resolution = float(grid['resolution_m'])
        if (
            frame_id != 'map'
            or not math.isfinite(resolution)
            or resolution <= 0.0
            or len(grid['cells']) != grid['width'] * grid['height']
            or not path_xy
            or len(goal_map_xy) != 2
            or not all(math.isfinite(float(value)) for value in goal_map_xy)
        ):
            return False
        points = tuple(
            (float(point[0]), float(point[1])) for point in path_xy
        )
        if any(not math.isfinite(value) for point in points for value in point):
            return False
        goal_cell = world_to_grid_cell(grid, *goal_map_xy)
        endpoint_cell = world_to_grid_cell(grid, *points[-1])
        if goal_cell is None or endpoint_cell != goal_cell:
            return False

        for point in points:
            if world_cell_value(grid, *point) != 0:
                return False
        cells = [world_to_grid_cell(grid, *point) for point in points]
        for start, end in zip(cells, cells[1:]):
            if start is None or end is None:
                return False
            x, y = start
            end_x, end_y = end
            dx, dy = end_x - x, end_y - y
            nx, ny = abs(dx), abs(dy)
            sign_x = 1 if dx > 0 else -1 if dx < 0 else 0
            sign_y = 1 if dy > 0 else -1 if dy < 0 else 0
            ix = iy = 0
            while ix < nx or iy < ny:
                decision = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx
                if decision == 0:
                    side_cells = ((x + sign_x, y), (x, y + sign_y))
                    for column, row in side_cells:
                        if not (0 <= column < grid['width'] and 0 <= row < grid['height']):
                            return False
                        if grid['cells'][row * grid['width'] + column] != 0:
                            return False
                    x += sign_x
                    y += sign_y
                    ix += 1
                    iy += 1
                elif decision < 0:
                    x += sign_x
                    ix += 1
                else:
                    y += sign_y
                    iy += 1
                if grid['cells'][y * grid['width'] + x] != 0:
                    return False
        return True
    except (KeyError, TypeError, ValueError, ZeroDivisionError, OverflowError):
        return False


def post_stop_reference_failures(
    samples: list[tuple[float, float]],
    *,
    settled_at: float,
    observation_s: float = 2.0,
    tolerance: float = 1e-3,
    edge_tolerance_s: float = 0.25,
    maximum_gap_s: float = 0.5,
) -> list[str]:
    """Validate every controller reference throughout the settled Stop window."""
    end = settled_at + observation_s
    window = [
        (stamp, magnitude) for stamp, magnitude in samples
        if math.isfinite(stamp) and settled_at <= stamp <= end
    ]
    failures = []
    if len(window) < 2:
        failures.append('fewer than two controller-reference samples after Stop')
    if any(not math.isfinite(stamp) for stamp, _ in samples):
        failures.append('non-finite controller reference timestamp after settled Stop')
    if window and (
        window[0][0] > settled_at + edge_tolerance_s
        or end - window[-1][0] > edge_tolerance_s
        or any(
            right[0] - left[0] > maximum_gap_s
            for left, right in zip(window, window[1:])
        )
    ):
        failures.append('controller-reference samples do not cover the full Stop window')
    if any(not math.isfinite(magnitude) for _, magnitude in window):
        failures.append('non-finite controller reference appeared after settled Stop')
    if any(
        math.isfinite(magnitude) and magnitude > tolerance
        for _, magnitude in window
    ):
        failures.append('nonzero controller reference appeared after settled Stop')
    return failures


def free_map_coverage_increased(baseline, observations) -> bool:
    """Require additional known-free cells; new occupied cells alone do not count."""
    maximum_free = max(
        (observation['free_cells'] for observation in observations),
        default=baseline['free_cells'],
    )
    return maximum_free > baseline['free_cells']


def laser_endpoint_in_base(transform, *, distance_m: float, angle_rad: float):
    """Transform one planar LiDAR endpoint into base coordinates."""
    transform = transform.transform
    x = distance_m * math.cos(angle_rad)
    y = distance_m * math.sin(angle_rad)
    q = transform.rotation
    tx, ty, tz = transform.translation.x, transform.translation.y, transform.translation.z
    rotated_x = (1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * x \
        + 2.0 * (q.x * q.y - q.z * q.w) * y
    rotated_y = 2.0 * (q.x * q.y + q.z * q.w) * x \
        + (1.0 - 2.0 * (q.x * q.x + q.z * q.z)) * y
    rotated_z = 2.0 * (q.x * q.z - q.y * q.w) * x \
        + 2.0 * (q.y * q.z + q.x * q.w) * y
    return tx + rotated_x, ty + rotated_y, tz + rotated_z


class FrontierProbe(NavigationAcceptance):
    """Observe coverage, goal accuracy, ground-truth collision and stop output."""

    def __init__(self, world_path: Path, diagnostics_directory: Path) -> None:
        """Subscribe to exploration acceptance measurements for one world."""
        super().__init__(0.0, 0.0, 1.0, 0.35, _load_world_geometry(world_path))
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import OccupancyGrid, Path
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.latest_grid: dict[str, Any] | None = None
        self.path_receipt_count = 0
        self.path_history = deque(maxlen=200)
        self.map_receipt_count = 0
        self.latest_map_stamp_ns: int | None = None
        self.scan_count = 0
        self.raw_scan_count = 0
        self.latest_scan: dict[str, Any] | None = None
        self.latest_raw_scan: dict[str, Any] | None = None
        self.map_history: list[tuple[float, dict[str, Any]]] = []
        self.last_truth_xy: tuple[float, float] | None = None
        self.last_truth_yaw: float | None = None
        self.latest_truth_stamp_ns: int | None = None
        self.latest_truth_pose: tuple[float, float, float] | None = None
        self.latest_truth_frame_id: str | None = None
        self.truth_history = deque(maxlen=1000)
        self.map_world_alignment: dict[str, Any] | None = None
        self.map_world_alignment_error: str | None = None
        self.map_world_transform: tuple[float, float, float] | None = None
        self.initial_map_world_alignment: dict[str, Any] | None = None
        self.goal_accuracy_failures: list[str] = []
        self.reference_samples: list[tuple[float, float]] = []
        self.goal_accuracy: list[dict[str, float]] = []
        self.sim_clock_ns: int | None = None
        self.diagnostics_directory = diagnostics_directory
        self.diagnostics_directory.mkdir(parents=True, exist_ok=True)
        self._pending_scans: dict[int, dict[str, Any]] = {}
        self.scan_pair_count = 0
        self._last_scan_pair_write_at = -math.inf
        self.latest_scan_pair: tuple[Any, Any, int] | None = None
        self.hidden_region_history: list[
            tuple[float, tuple[int | None, ...]]
        ] = []
        self.hidden_region_baseline_values: tuple[int | None, ...] | None = None
        self.exploration_started_at: float | None = None
        self._scan_pair_csv = diagnostics_directory / 'raw-filtered-scan-pairs.csv'
        self._scan_pair_jsonl = diagnostics_directory / 'raw-filtered-scan-pairs.jsonl'
        self.create_subscription(Clock, '/clock', self._clock_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self._map_callback, map_qos)
        self.create_subscription(Path, '/plan', self._path_callback, 10)
        self.create_subscription(
            LaserScan, '/scan_raw', self._raw_scan_callback, scan_subscription_qos(),
        )
        self.create_subscription(
            LaserScan, '/scan', self._scan_callback, scan_subscription_qos(),
        )
        self.create_subscription(
            TwistStamped,
            '/mecanum_drive_controller/reference',
            self._reference_callback,
            10,
        )

    def _truth_callback(self, message) -> None:
        """Record ground-truth position and inherited collision checks."""
        super()._truth_callback(message)
        pose = message.pose.pose
        self.last_truth_xy = (pose.position.x, pose.position.y)
        self.last_truth_yaw = quaternion_yaw(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self.latest_truth_stamp_ns = self._scan_stamp_ns(message)
        self.latest_truth_pose = (
            pose.position.x,
            pose.position.y,
            self.last_truth_yaw,
        )
        self.latest_truth_frame_id = message.header.frame_id
        self.truth_history.append({
            'stamp_ns': self.latest_truth_stamp_ns,
            'frame_id': self.latest_truth_frame_id,
            'pose': self.latest_truth_pose,
            'received_monotonic_s': time.monotonic(),
        })

    def update_map_world_alignment(self) -> None:
        """Pair TF with the newest recent Gazebo sample available at its exact stamp."""
        if self.latest_truth_stamp_ns is None:
            return
        from rclpy.time import Time

        for sample in reversed(self.truth_history):
            if self.latest_truth_stamp_ns - sample['stamp_ns'] > MAX_ALIGNMENT_AGE_NS:
                break
            if (self.map_world_alignment is not None
                    and sample['stamp_ns'] <= self.map_world_alignment['stamp_ns']):
                return
            try:
                stamp = Time(
                    nanoseconds=sample['stamp_ns'],
                    clock_type=self.get_clock().clock_type,
                )
                transform = self.tf_buffer.lookup_transform(
                    'map', 'base_footprint', stamp,
                )
                break
            except Exception as error:
                self.map_world_alignment_error = str(error)
        else:
            return
        if self.latest_truth_stamp_ns - sample['stamp_ns'] > MAX_ALIGNMENT_AGE_NS:
            return
        value = transform.transform
        map_pose = (
            value.translation.x,
            value.translation.y,
            quaternion_yaw(
                value.rotation.x, value.rotation.y,
                value.rotation.z, value.rotation.w,
            ),
        )
        transform_stamp_ns = (
            transform.header.stamp.sec * 1_000_000_000
            + transform.header.stamp.nanosec
        )
        self.map_world_alignment = {
            'stamp_ns': sample['stamp_ns'],
            'tf_stamp_ns': transform_stamp_ns,
            'frame_id': sample['frame_id'],
            'map_pose': map_pose,
            'world_pose': sample['pose'],
        }
        self.map_world_alignment_error = None

    def nearest_truth_sample(self, stamp_ns: int) -> dict[str, Any] | None:
        """Return the closest timestamped Gazebo pose for a scan/map sample."""
        if not self.truth_history:
            return None
        sample = min(
            self.truth_history,
            key=lambda value: abs(value['stamp_ns'] - stamp_ns),
        )
        return {
            **sample,
            'stamp_delta_ns': sample['stamp_ns'] - stamp_ns,
        }

    def freeze_map_world_transform(self) -> bool:
        """Freeze the stationary pre-motion frame anchor for goal accuracy."""
        if (self.map_world_alignment is None or self.latest_truth_stamp_ns is None
                or self.sim_clock_ns is None
                or max(self.latest_truth_stamp_ns, self.sim_clock_ns)
                - self.map_world_alignment['stamp_ns'] > MAX_ALIGNMENT_AGE_NS):
            return False
        alignment = dict(self.map_world_alignment)
        self.map_world_transform = map_world_transform_from_pose_pair(
            map_pose=alignment['map_pose'],
            world_pose=alignment['world_pose'],
        )
        self.initial_map_world_alignment = alignment
        return True

    def _clock_callback(self, message) -> None:
        self.sim_clock_ns = (
            message.clock.sec * 1_000_000_000 + message.clock.nanosec
        )

    def _map_callback(self, message) -> None:
        """Save map content and geometry with its local reception time."""
        info = message.info
        origin = info.origin
        received_at = time.monotonic()
        grid = summarize_grid(
            info.width,
            info.height,
            float(info.resolution),
            message.data,
        )
        grid.update({
            'origin_x': origin.position.x,
            'origin_y': origin.position.y,
            'origin_yaw': quaternion_yaw(
                origin.orientation.x,
                origin.orientation.y,
                origin.orientation.z,
                origin.orientation.w,
            ),
            'cells': tuple(message.data),
            'stamp_ns': (
                message.header.stamp.sec * 1_000_000_000
                + message.header.stamp.nanosec
            ),
            'frame_id': message.header.frame_id,
            'received_monotonic_s': received_at,
        })
        self.latest_grid = grid
        self.map_receipt_count += 1
        self.latest_map_stamp_ns = grid['stamp_ns']
        self.map_history.append((received_at, {
            key: grid[key] for key in (
                'width', 'height', 'resolution_m', 'known_cells',
                'free_cells', 'occupied_cells', 'known_area_m2', 'stamp_ns',
            )
        }))
        self.hidden_region_history.append((
            received_at,
            hidden_region_map_values(grid, self.map_world_transform),
        ))

    def _path_callback(self, message) -> None:
        """Retain global planner paths so acceptance can inspect their cells."""
        stamp = message.header.stamp
        self.path_receipt_count += 1
        self.path_history.append({
            'receipt_count': self.path_receipt_count,
            'received_monotonic_s': time.monotonic(),
            'stamp_ns': stamp.sec * 1_000_000_000 + stamp.nanosec,
            'frame_id': message.header.frame_id,
            'path_xy': tuple(
                (pose.pose.position.x, pose.pose.position.y)
                for pose in message.poses
            ),
            'map_snapshot': dict(self.latest_grid) if self.latest_grid else None,
        })

    def _scan_callback(self, message) -> None:
        """Track the latest scan coverage to diagnose sparse startup maps."""
        self.scan_count += 1
        self.latest_scan = summarize_scan(
            message.ranges,
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
            message.scan_time,
        )
        self._record_scan('filtered', message, self.latest_scan)

    def _raw_scan_callback(self, message) -> None:
        """Observe the driver-side scan before self-return masking."""
        self.raw_scan_count += 1
        self.latest_raw_scan = summarize_scan(
            message.ranges,
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
            message.scan_time,
        )
        self._record_scan('raw', message, self.latest_raw_scan)

    @staticmethod
    def _scan_stamp_ns(message) -> int:
        stamp = message.header.stamp
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    @staticmethod
    def _range_text(value: float) -> str:
        if math.isnan(value):
            return 'nan'
        if math.isinf(value):
            return '+inf' if value > 0.0 else '-inf'
        return f'{value:.7f}'

    @staticmethod
    def _range_status(value: float, range_min: float, range_max: float) -> str:
        if math.isnan(value):
            return 'nan'
        if math.isinf(value):
            return 'positive_infinity' if value > 0.0 else 'negative_infinity'
        if value < range_min:
            return 'below_range_min'
        if value > range_max:
            return 'above_range_max'
        return 'finite_return'

    def _record_scan(self, kind: str, message, summary: dict[str, Any]) -> None:
        stamp_ns = self._scan_stamp_ns(message)
        pair = self._pending_scans.setdefault(stamp_ns, {})
        pair[kind] = (message, summary)
        if 'raw' in pair and 'filtered' in pair:
            raw_message, raw_summary = pair['raw']
            filtered_message, filtered_summary = pair['filtered']
            self.scan_pair_count += 1
            self.latest_scan_pair = (raw_message, filtered_message, stamp_ns)
            now = time.monotonic()
            if (
                self.scan_pair_count == 1
                or now - self._last_scan_pair_write_at >= 5.0
            ):
                counts = scan_pair_diagnostics(
                    raw_message.ranges,
                    filtered_message.ranges,
                    raw_message.range_min,
                    raw_message.range_max,
                )
                pair_info = {
                    'stamp_ns': stamp_ns,
                    'sim_clock_ns': self.sim_clock_ns,
                    'raw': raw_summary,
                    'filtered': filtered_summary,
                    'counts': counts,
                    'map_receipt_count': self.map_receipt_count,
                    'latest_map_stamp_ns': self.latest_map_stamp_ns,
                    'map_summary': (
                        {
                            key: self.latest_grid[key]
                            for key in (
                                'width', 'height', 'resolution_m', 'origin_x',
                                'origin_y', 'origin_yaw', 'free_cells',
                                'occupied_cells', 'known_cells', 'stamp_ns',
                            )
                        }
                        if self.latest_grid is not None else None
                    ),
                    'ground_truth_nearest': self.nearest_truth_sample(stamp_ns),
                    'tf_at_scan': self.tf_diagnostics(
                        stamp_ns,
                        raw_message.header.frame_id or 'lidar_link',
                    ),
                }
                from rclpy.time import Time

                scan_transform = None
                try:
                    scan_transform = self.tf_buffer.lookup_transform(
                        'base_footprint',
                        raw_message.header.frame_id or 'lidar_link',
                        Time(
                            nanoseconds=stamp_ns,
                            clock_type=self.get_clock().clock_type,
                        ),
                    )
                    pair_info['base_to_lidar_tf_stamp_ns'] = (
                        scan_transform.header.stamp.sec * 1_000_000_000
                        + scan_transform.header.stamp.nanosec
                    )
                except Exception as error:
                    pair_info['base_to_lidar_tf_error'] = str(error)
                with self._scan_pair_jsonl.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(pair_info, sort_keys=True) + '\n')
                csv_exists = self._scan_pair_csv.exists()
                with self._scan_pair_csv.open(
                    'a', encoding='utf-8', newline='',
                ) as stream:
                    writer = csv.writer(stream)
                    if not csv_exists:
                        writer.writerow((
                            'stamp_ns', 'sim_clock_ns', 'index', 'angle_rad',
                            'raw_range', 'raw_status', 'filtered_range',
                            'filtered_status', 'raw_base_x', 'raw_base_y',
                            'raw_base_z', 'filtered_base_x', 'filtered_base_y',
                            'filtered_base_z',
                        ))
                    for index, (raw_value, filtered_value) in enumerate(zip(
                        raw_message.ranges, filtered_message.ranges,
                    )):
                        angle = (
                            raw_message.angle_min
                            + index * raw_message.angle_increment
                        )
                        raw_endpoint = None
                        filtered_endpoint = None
                        if scan_transform is not None:
                            if (
                                math.isfinite(raw_value)
                                and raw_message.range_min <= raw_value <= raw_message.range_max
                            ):
                                raw_endpoint = laser_endpoint_in_base(
                                    scan_transform,
                                    distance_m=raw_value,
                                    angle_rad=angle,
                                )
                            if (
                                math.isfinite(filtered_value)
                                and filtered_message.range_min
                                <= filtered_value <= filtered_message.range_max
                            ):
                                filtered_endpoint = laser_endpoint_in_base(
                                    scan_transform,
                                    distance_m=filtered_value,
                                    angle_rad=angle,
                                )
                        writer.writerow((
                            stamp_ns,
                            self.sim_clock_ns,
                            index,
                            f'{angle:.8f}',
                            self._range_text(raw_value),
                            self._range_status(
                                raw_value,
                                raw_message.range_min,
                                raw_message.range_max,
                            ),
                            self._range_text(filtered_value),
                            self._range_status(
                                filtered_value,
                                filtered_message.range_min,
                                filtered_message.range_max,
                            ),
                            *(
                                tuple(f'{coordinate:.7f}' for coordinate in raw_endpoint)
                                if raw_endpoint is not None else ('', '', '')
                            ),
                            *(
                                tuple(
                                    f'{coordinate:.7f}'
                                    for coordinate in filtered_endpoint
                                )
                                if filtered_endpoint is not None else ('', '', '')
                            ),
                        ))
                self._last_scan_pair_write_at = now
                svg_path = (
                    self.diagnostics_directory
                    / ('scan-pair-first.svg' if self.scan_pair_count == 1
                       else 'scan-pair-latest.svg')
                )
                svg_path.write_text(
                    scan_pair_svg(
                        raw_message,
                        filtered_message,
                        f'Raw and filtered scan · stamp {stamp_ns}',
                    ),
                    encoding='utf-8',
                )
            del self._pending_scans[stamp_ns]
        while len(self._pending_scans) > 8:
            self._pending_scans.pop(next(iter(self._pending_scans)))

    def tf_diagnostics(
        self,
        at_stamp_ns: int | None = None,
        lidar_frame: str = 'lidar_link',
    ) -> dict[str, Any]:
        """Capture timestamped transforms, optionally at an exact scan stamp."""
        from rclpy.time import Time

        query = (
            Time()
            if at_stamp_ns is None
            else Time(
                nanoseconds=at_stamp_ns,
                clock_type=self.get_clock().clock_type,
            )
        )
        transforms = {}
        for target, source in (
            ('map', 'odom'),
            ('odom', 'base_footprint'),
            ('base_footprint', 'base_link'),
            ('map', 'base_footprint'),
            ('base_footprint', lidar_frame),
        ):
            try:
                message = self.tf_buffer.lookup_transform(target, source, query)
            except Exception as error:
                transforms[f'{target}->{source}'] = {'error': str(error)}
                continue
            value = message.transform
            transforms[f'{target}->{source}'] = {
                'stamp_ns': (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                ),
                'query_stamp_ns': at_stamp_ns,
                'stamp_delta_ns': (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                    - at_stamp_ns
                    if at_stamp_ns is not None else None
                ),
                'translation': [
                    value.translation.x, value.translation.y, value.translation.z,
                ],
                'rotation_xyzw': [
                    value.rotation.x, value.rotation.y,
                    value.rotation.z, value.rotation.w,
                ],
            }
        return transforms

    def write_map_diagnostics(
        self,
        directory: Path,
        gateway_pose: dict[str, float] | None,
    ) -> None:
        """Preserve the latest occupancy grid and a local clearance heatmap."""
        grid = self.latest_grid
        if grid is None:
            return
        metadata = {key: value for key, value in grid.items() if key != 'cells'}
        metadata['cells'] = list(grid['cells'])
        (directory / 'latest-map.json').write_text(
            json.dumps(metadata, sort_keys=True), encoding='utf-8',
        )
        width, height = grid['width'], grid['height']
        cells = grid['cells']

        def shade(value: int) -> int:
            if value < 0:
                # Nav2 trinary maps convert pixels to occupancy as 255-pixel.
                # Mid-gray 127 stays between free_thresh and occupied_thresh.
                return 127
            if value == 0:
                return 254
            return 0 if value >= 50 else 127

        image = bytes(
            shade(cells[row * width + column])
            for row in range(height - 1, -1, -1)
            for column in range(width)
        )
        (directory / 'latest-map.pgm').write_bytes(
            f'P5\n{width} {height}\n255\n'.encode('ascii') + image,
        )
        (directory / 'latest-map.yaml').write_text(
            'image: latest-map.pgm\n'
            f'resolution: {grid["resolution_m"]:.9f}\n'
            'origin: ['
            f'{grid["origin_x"]:.9f}, {grid["origin_y"]:.9f}, '
            f'{grid["origin_yaw"]:.9f}]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n'
            'mode: trinary\n',
            encoding='utf-8',
        )

        pose = gateway_pose
        if pose is None:
            return
        if isinstance(pose, dict):
            x, y = float(pose['x']), float(pose['y'])
        else:
            x, y = pose
        local_x, local_y = self._world_to_local(grid, x, y)
        center_column = math.floor(local_x / grid['resolution_m'])
        center_row = math.floor(local_y / grid['resolution_m'])
        radius_cells = math.ceil(1.0 / grid['resolution_m'])
        side = radius_cells * 2 + 1
        clearance_values = []
        obstacle_offsets = [
            (dx, dy, max(
                0.0,
                math.hypot(dx * grid['resolution_m'], dy * grid['resolution_m'])
                - math.sqrt(2.0) * 0.5 * grid['resolution_m'],
            ))
            for dy in range(-radius_cells, radius_cells + 1)
            for dx in range(-radius_cells, radius_cells + 1)
        ]
        for row in range(center_row - radius_cells, center_row + radius_cells + 1):
            for column in range(
                center_column - radius_cells, center_column + radius_cells + 1,
            ):
                if not (0 <= column < width and 0 <= row < height):
                    clearance_values.append(0)
                    continue
                value = cells[row * width + column]
                if value < 0:
                    clearance_values.append(48)
                elif value >= 50:
                    clearance_values.append(0)
                elif value > 0:
                    clearance_values.append(80)
                else:
                    nearest = 1.0
                    for dx, dy, distance in obstacle_offsets:
                        if distance >= nearest:
                            continue
                        neighbor_x, neighbor_y = column + dx, row + dy
                        if not (
                            0 <= neighbor_x < width and 0 <= neighbor_y < height
                        ):
                            nearest = min(nearest, distance)
                        elif cells[neighbor_y * width + neighbor_x] != 0:
                            nearest = distance
                    clearance_values.append(round(255.0 * min(nearest, 1.0)))
        clearance_image = bytes(
            clearance_values[row * side + column]
            for row in range(side - 1, -1, -1)
            for column in range(side)
        )
        (directory / 'clearance-near-start.pgm').write_bytes(
            f'P5\n{side} {side}\n255\n'.encode('ascii') + clearance_image,
        )

    @staticmethod
    def _world_to_local(grid: dict[str, Any], x: float, y: float) -> tuple[float, float]:
        dx, dy = x - grid['origin_x'], y - grid['origin_y']
        cosine, sine = math.cos(grid['origin_yaw']), math.sin(grid['origin_yaw'])
        return cosine * dx + sine * dy, -sine * dx + cosine * dy

    def _reference_callback(self, message) -> None:
        """Record the controller reference magnitude for Stop verification."""
        twist = message.twist
        magnitude = math.sqrt(
            twist.linear.x ** 2 + twist.linear.y ** 2 + twist.angular.z ** 2
        )
        self.reference_samples.append((time.monotonic(), magnitude))


class GatewaySession:
    """Track dashboard gateway state and send acknowledged session commands."""

    def __init__(
        self,
        node: FrontierProbe,
        diagnostics_directory: Path | None = None,
    ) -> None:
        """Initialize state collected from the WebSocket and ROS node."""
        self.node = node
        self.diagnostics_directory = diagnostics_directory
        self._last_progress_write_at = -math.inf
        self.exploration: dict[str, Any] = {}
        self.snapshot: dict[str, Any] = {}
        self.acks: dict[str, dict[str, Any]] = {}
        self.current_goal: dict[str, float] | None = None
        self.last_goal: dict[str, float] | None = None
        self.goals: list[dict[str, float]] = []
        self.goal_dispatches: list[dict[str, Any]] = []
        self.goal_dispatch_keys: set[tuple[Any, ...]] = set()
        self.previous_navigation_state: str | None = None
        self.navigation_state = 'unknown'
        self.last_fresh_pose: dict[str, float] | None = None

    def consume(self, message: dict[str, Any]) -> None:
        """Update the latest gateway snapshot or exploration event."""
        kind = message.get('type')
        if kind == 'ack' and isinstance(message.get('requestId'), str):
            self.acks[message['requestId']] = message
        elif kind == 'exploration_state' and isinstance(message.get('payload'), dict):
            self.exploration = message['payload']
            goal = self.exploration.get('currentGoal')
            self.current_goal = goal if isinstance(goal, dict) else None
            if self.current_goal is not None:
                point = {
                    'x': float(self.current_goal['x']),
                    'y': float(self.current_goal['y']),
                    'yaw': float(self.current_goal['yaw']),
                }
                self.last_goal = point
                if distinct_goal(self.goals, point):
                    self.goals.append(point)
                self._record_goal_dispatch(point)
        elif kind == 'snapshot' and isinstance(message.get('payload'), dict):
            self.snapshot = message['payload']
            pose = self.snapshot.get('pose')
            if isinstance(pose, dict):
                self.last_fresh_pose = dict(pose)
            navigation = self.snapshot.get('navigation')
            if isinstance(navigation, dict):
                state = str(navigation.get('state', 'unknown'))
                self.previous_navigation_state = self.navigation_state
                self.navigation_state = state
                if (
                    state == 'succeeded'
                    and self.previous_navigation_state != 'succeeded'
                    and self.last_goal is not None
                    and self.node.last_truth_xy is not None
                ):
                    map_world_transform = self.node.map_world_transform
                    if map_world_transform is None:
                        self.node.goal_accuracy_failures.append(
                            'no frozen pre-motion map-to-world transform at goal result'
                        )
                    else:
                        error, world_goal_xy = map_goal_world_error(
                            (self.last_goal['x'], self.last_goal['y']),
                            map_world_transform=map_world_transform,
                            world_xy=self.node.last_truth_xy,
                        )
                        self.node.goal_accuracy.append({
                            'map_goal_x': self.last_goal['x'],
                            'map_goal_y': self.last_goal['y'],
                            'world_goal_xy': world_goal_xy,
                            'map_world_anchor': self.node.initial_map_world_alignment,
                            'error_m': error,
                        })
        if (
            self.diagnostics_directory is not None
            and kind in {'exploration_state', 'snapshot', 'ack'}
        ):
            self._write_trace({
                'type': 'gateway_event',
                'received_monotonic_s': time.monotonic(),
                'sim_clock_ns': self.node.sim_clock_ns,
                'message': message,
            })

    def _record_goal_dispatch(self, point: dict[str, float]) -> None:
        """Capture the observed candidate, map receipt and robot pose together."""
        attempts = self.exploration.get('attempts')
        key = (
            attempts,
            round(point['x'], 6),
            round(point['y'], 6),
            round(point['yaw'], 6),
        )
        if key in self.goal_dispatch_keys:
            return
        self.goal_dispatch_keys.add(key)

        grid = self.node.latest_grid
        grid_snapshot = None
        if grid is not None:
            grid_snapshot = dict(grid)
            grid_snapshot['cells'] = tuple(grid['cells'])
        alignment = self.node.map_world_alignment
        map_pose = alignment.get('map_pose') if isinstance(alignment, dict) else None
        robot_map_xy = map_pose[:2] if map_pose is not None else None
        self.goal_dispatches.append({
            'goal': dict(point),
            'attempts': attempts,
            'received_monotonic_s': time.monotonic(),
            'map_receipt_count': self.node.map_receipt_count,
            'map_stamp_ns': self.node.latest_map_stamp_ns,
            'path_receipt_count': getattr(self.node, 'path_receipt_count', 0),
            'map_world_alignment': alignment,
            'robot_map_xy': robot_map_xy,
            'map': grid_snapshot,
            'goal_cell_value': (
                world_cell_value(grid_snapshot, point['x'], point['y'])
                if grid_snapshot is not None else None
            ),
            'known_free_path': validate_goal_dispatch(
                grid_snapshot,
                robot_map_xy,
                (point['x'], point['y']),
            ),
            'global_path_matched': False,
            'global_path_known_free': True,
        })
        self._write_goal_dispatch(len(self.goal_dispatches) - 1)

    def _write_goal_dispatch(self, index: int) -> None:
        if self.diagnostics_directory is None:
            return
        path = self.diagnostics_directory / f'goal-dispatch-{index + 1:02d}.json'
        path.write_text(
            json.dumps(self.goal_dispatches[index], sort_keys=True),
            encoding='utf-8',
        )

    def _match_goal_paths(self) -> None:
        """Attach each post-dispatch planner path to its matching frontier."""
        paths = getattr(self.node, 'path_history', ())
        for index, dispatch in enumerate(self.goal_dispatches):
            grid = dispatch.get('map')
            if grid is None:
                continue
            goal = dispatch['goal']
            goal_xy = (goal['x'], goal['y'])
            minimum_receipt = dispatch.get(
                'last_path_receipt_count', dispatch['path_receipt_count'],
            )
            goal_cell = world_to_grid_cell(grid, *goal_xy)
            for path in paths:
                if path['receipt_count'] <= minimum_receipt:
                    continue
                points = path['path_xy']
                if (
                    not points
                    or goal_cell is None
                    or world_to_grid_cell(grid, *points[-1]) != goal_cell
                ):
                    continue
                dispatch.update({
                    'global_path_matched': True,
                    'global_path_known_free': (
                        dispatch['global_path_known_free']
                        and validate_global_path(
                            path.get('map_snapshot') or grid,
                            frame_id=path['frame_id'],
                            path_xy=points,
                            goal_map_xy=goal_xy,
                        )
                    ),
                    'global_path_receipt_count': path['receipt_count'],
                    'last_path_receipt_count': path['receipt_count'],
                    'global_path_stamp_ns': path['stamp_ns'],
                    'global_path_frame_id': path['frame_id'],
                    'global_path_xy': points,
                })
                self._write_goal_dispatch(index)
                break

    def _goal_dispatch_summaries(self) -> list[dict[str, Any]]:
        """Return goal-time proof without duplicating map cell arrays in traces."""
        summaries = []
        for evidence in self.goal_dispatches:
            summary = {
                key: value for key, value in evidence.items() if key != 'map'
            }
            grid = evidence.get('map')
            summary['map'] = (
                {
                    key: value for key, value in grid.items()
                    if key not in {'cells', 'received_monotonic_s'}
                }
                if isinstance(grid, dict) else None
            )
            summaries.append(summary)
        return summaries

    def _hidden_region_progress(self) -> dict[str, int | bool] | None:
        """Summarize fixed-region observations received after Auto Mapping starts."""
        baseline = self.node.hidden_region_baseline_values
        started_at = self.node.exploration_started_at
        if baseline is None or started_at is None:
            return None
        observations = [
            values for received_at, values in self.node.hidden_region_history
            if received_at >= started_at
        ]
        return hidden_region_free_growth(baseline, observations)

    async def wait_for_map_world_anchor(self, socket, timeout: float) -> None:
        """Wait boundedly for a timestamp-paired truth pose and map TF anchor."""
        deadline = time.monotonic() + timeout
        while True:
            if self.node.freeze_map_world_transform():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(
                    'could not anchor map frame to Gazebo world before motion: '
                    f'truth_stamp={self.node.latest_truth_stamp_ns}, '
                    f'alignment_error={self.node.map_world_alignment_error}'
                )
            await self.receive_one(socket, timeout=min(0.1, remaining))

    def _write_trace(self, message: dict[str, Any]) -> None:
        if self.diagnostics_directory is None:
            return
        trace_path = self.diagnostics_directory / 'gateway-trace.jsonl'
        with trace_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(message, sort_keys=True) + '\n')

    def _write_progress(self) -> None:
        now = time.monotonic()
        if self.diagnostics_directory is None or now - self._last_progress_write_at < 2.0:
            return
        grid = self.node.latest_grid
        grid_summary = (
            {
                key: value for key, value in grid.items()
                if key not in {'cells', 'received_monotonic_s'}
            }
            if grid is not None else None
        )
        self._write_trace({
            'type': 'progress',
            'received_monotonic_s': now,
            'sim_clock_ns': self.node.sim_clock_ns,
            'exploration': self.exploration,
            'navigation': self.snapshot.get('navigation'),
            'can_start': self.exploration.get('canStart'),
            'readiness_reason': self.exploration.get('readinessReason'),
            'current_goal': self.current_goal,
            'distinct_goal_count': len(self.goals),
            'goal_dispatches': self._goal_dispatch_summaries(),
            'gateway_pose': self.snapshot.get('pose'),
            'last_fresh_pose': self.last_fresh_pose,
            'localization_health': (
                self.snapshot.get('health', {}).get('localization')
                if isinstance(self.snapshot.get('health'), dict) else None
            ),
            'map_receipt_count': self.node.map_receipt_count,
            'latest_map_stamp_ns': self.node.latest_map_stamp_ns,
            'map': grid_summary,
            'scan_receipt_count': self.node.scan_count,
            'raw_scan_receipt_count': self.node.raw_scan_count,
            'paired_scan_count': self.node.scan_pair_count,
            'latest_filtered_scan': self.node.latest_scan,
            'latest_raw_scan': self.node.latest_raw_scan,
            'ground_truth_xy': self.node.last_truth_xy,
            'ground_truth_yaw': self.node.last_truth_yaw,
            'tf': self.node.tf_diagnostics(),
            'map_world_alignment': self.node.map_world_alignment,
            'map_world_alignment_error': self.node.map_world_alignment_error,
            'map_world_transform': self.node.map_world_transform,
            'hidden_region_progress': self._hidden_region_progress(),
        })
        self._last_progress_write_at = now

    def write_final_diagnostics(self, failure: str | None) -> None:
        """Write a final map, transform, scan and Gateway state snapshot."""
        if self.diagnostics_directory is None:
            return
        gateway_pose = self.last_fresh_pose
        self.node.write_map_diagnostics(self.diagnostics_directory, gateway_pose)
        diagnostics = {
            'failure': failure,
            'sim_clock_ns': self.node.sim_clock_ns,
            'gateway_exploration': self.exploration,
            'gateway_snapshot': self.snapshot,
            'navigation_state': self.navigation_state,
            'current_goal': self.current_goal,
            'distinct_goals': self.goals,
            'goal_dispatches': self._goal_dispatch_summaries(),
            'hidden_region_progress': self._hidden_region_progress(),
            'successful_goal_accuracy': self.node.goal_accuracy,
            'map_receipt_count': self.node.map_receipt_count,
            'latest_map_stamp_ns': self.node.latest_map_stamp_ns,
            'latest_map': (
                {
                    key: value for key, value in self.node.latest_grid.items()
                    if key != 'cells'
                }
                if self.node.latest_grid is not None else None
            ),
            'raw_scan_receipt_count': self.node.raw_scan_count,
            'filtered_scan_receipt_count': self.node.scan_count,
            'paired_scan_count': self.node.scan_pair_count,
            'latest_raw_scan': self.node.latest_raw_scan,
            'latest_filtered_scan': self.node.latest_scan,
            'last_fresh_gateway_pose': self.last_fresh_pose,
            'ground_truth_pose': {
                'xy': self.node.last_truth_xy,
                'yaw': self.node.last_truth_yaw,
            },
            'ground_truth_map_xy': (
                world_to_map_xy(
                    self.node.last_truth_xy,
                    self.node.map_world_transform,
                )
                if (
                    self.node.last_truth_xy is not None
                    and self.node.map_world_transform is not None
                ) else None
            ),
            'tf': self.node.tf_diagnostics(),
            'map_world_alignment': self.node.map_world_alignment,
            'map_world_alignment_error': self.node.map_world_alignment_error,
            'map_world_transform': self.node.map_world_transform,
            'initial_map_world_alignment': self.node.initial_map_world_alignment,
            'goal_accuracy_failures': self.node.goal_accuracy_failures,
            'clearance_image_legend': {
                'file': 'clearance-near-start.pgm',
                'unknown_cell_gray': 48,
                'occupied_cell_gray': 0,
                'uncertain_cell_gray': 80,
                'free_cell_gray': (
                    'proportional to conservative clearance in metres, '
                    'capped at 1.0 m'
                ),
            },
        }
        (self.diagnostics_directory / 'final-diagnostics.json').write_text(
            json.dumps(diagnostics, indent=2, sort_keys=True),
            encoding='utf-8',
        )
        if self.node.latest_scan_pair is not None:
            raw_message, filtered_message, stamp_ns = self.node.latest_scan_pair
            (self.diagnostics_directory / 'scan-pair-final.svg').write_text(
                scan_pair_svg(
                    raw_message,
                    filtered_message,
                    f'Latest raw and filtered scan · stamp {stamp_ns}',
                ),
                encoding='utf-8',
            )

    async def receive_one(self, socket, timeout: float = 0.1) -> None:
        """Receive one gateway message and spin ROS subscriptions once."""
        import aiohttp

        rclpy = sys.modules['rclpy']
        try:
            frame = await socket.receive(timeout=timeout)
        except asyncio.TimeoutError:
            frame = None
        if frame is not None and frame.type == aiohttp.WSMsgType.TEXT:
            try:
                payload = json.loads(frame.data)
            except json.JSONDecodeError as error:
                raise RuntimeError('gateway sent invalid JSON') from error
            if isinstance(payload, dict):
                self.consume(payload)
        elif frame is not None and frame.type in {
            aiohttp.WSMsgType.CLOSE,
            aiohttp.WSMsgType.CLOSED,
            aiohttp.WSMsgType.ERROR,
        }:
            raise RuntimeError('dashboard WebSocket disconnected')
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.node.update_map_world_alignment()
        self._match_goal_paths()
        self._write_progress()

    async def wait_for(self, socket, predicate, timeout: float, message: str):
        """Wait for a gateway-state predicate while servicing ROS callbacks."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            await self.receive_one(socket)
        readiness = ''
        if self.exploration.get('canStart') is False:
            reason = self.exploration.get('readinessReason') or 'not reported'
            readiness = f'; Auto Mapping readiness reason: {reason}'
        raise TimeoutError(f'timed out waiting for {message}{readiness}')

    async def command(self, socket, kind: str, timeout: float = 18.0) -> dict[str, Any]:
        """Send one gateway command and return its successful acknowledgement."""
        request_id = f'frontier-ci-{kind}-{time.monotonic_ns()}'
        await socket.send_json({
            'type': kind,
            'requestId': request_id,
            **({'mode': 'auto'} if kind == 'set_drive_mode' else {}),
        })
        await self.wait_for(
            socket,
            lambda: request_id in self.acks,
            timeout,
            f'{kind} acknowledgement',
        )
        result = self.acks.pop(request_id)
        if not result.get('ok'):
            raise RuntimeError(f'{kind} rejected: {result.get("error", "unknown error")}')
        return result


async def run_acceptance(options: argparse.Namespace) -> int:
    """Exercise Auto Mapping through the dashboard gateway and measure results."""
    import aiohttp
    import rclpy

    rclpy.init()
    node = None
    session_state = None
    failure_message = None
    maps_directory = options.maps_directory.expanduser().resolve()
    maps_directory.mkdir(parents=True, exist_ok=True)
    diagnostics_directory = (
        options.diagnostics_directory.expanduser().resolve()
        if options.diagnostics_directory is not None
        else maps_directory.parent / f'diagnostics-{int(time.time())}'
    )
    diagnostics_directory.mkdir(parents=True, exist_ok=True)

    try:
        node = FrontierProbe(options.world, diagnostics_directory)
        session_state = GatewaySession(node, diagnostics_directory)
        async with aiohttp.ClientSession() as client:
            async with client.ws_connect(
                options.gateway_url,
                headers={'Origin': 'http://127.0.0.1:8765'},
                heartbeat=5.0,
            ) as socket:
                await session_state.wait_for(
                    socket,
                    lambda: node.latest_grid is not None
                    and bool(session_state.snapshot.get('valid', True)),
                    options.readiness_timeout,
                    'an active dashboard connection and a fresh occupancy map',
                )
                await session_state.command(socket, 'set_drive_mode')
                await session_state.wait_for(
                    socket,
                    lambda: bool(session_state.exploration.get('canStart')),
                    options.readiness_timeout,
                    'fresh sensors, TF, controller and active Nav2 lifecycle',
                )
                await session_state.wait_for_map_world_anchor(
                    socket,
                    options.readiness_timeout,
                )
                baseline = dict(node.latest_grid)
                node.hidden_region_baseline_values = hidden_region_map_values(
                    baseline,
                    node.map_world_transform,
                )
                initial_region = hidden_region_free_growth(
                    node.hidden_region_baseline_values,
                    [],
                )
                if initial_region['initial_unknown_samples'] < 20:
                    raise RuntimeError(
                        'partitioned hidden-region precondition failed: '
                        f'only {initial_region["initial_unknown_samples"]} of '
                        f'{len(hidden_region_sample_points())} fixed 0.10 m samples '
                        'were unknown or outside the initial map'
                    )
                start_time = time.monotonic()
                node.exploration_started_at = start_time
                start_truth_xy = node.last_truth_xy
                await session_state.command(socket, 'start_exploration')
                print('[PASS] gateway accepted Auto Mapping without a manual goal', flush=True)

                paused = False
                pause_started = None
                stop_started = None
                stop_attempts = None
                stopped_since = None
                deadline = start_time + options.exploration_timeout
                first_goal_timeout = min(60.0, options.exploration_timeout)
                first_goal_deadline = start_time + first_goal_timeout
                while time.monotonic() < deadline:
                    await session_state.receive_one(socket)
                    state = session_state.exploration
                    current_goal = session_state.current_goal
                    terminal_failure = unexpected_terminal_state(
                        str(state.get('state', '')),
                        len(session_state.goals),
                        stop_requested=stop_started is not None,
                    )
                    if terminal_failure is not None:
                        gateway_pose = session_state.snapshot.get('pose')
                        gateway_xy = (
                            (gateway_pose['x'], gateway_pose['y'])
                            if isinstance(gateway_pose, dict)
                            else None
                        )
                        last_pose = session_state.last_fresh_pose
                        last_pose_xy = (
                            (last_pose['x'], last_pose['y'])
                            if isinstance(last_pose, dict)
                            else None
                        )
                        health = session_state.snapshot.get('health')
                        map_diagnostics = {
                            'sim_clock_ns': node.sim_clock_ns,
                            'map_receipt_count': node.map_receipt_count,
                            'latest_map_stamp_ns': node.latest_map_stamp_ns,
                            'map': (
                                {
                                    key: value for key, value in node.latest_grid.items()
                                    if key != 'cells'
                                }
                                if node.latest_grid is not None else None
                            ),
                            'scan_diagnostics': {
                                'raw_received_count': node.raw_scan_count,
                                'filtered_received_count': node.scan_count,
                                'paired_count': node.scan_pair_count,
                                'latest_raw_scan': node.latest_raw_scan,
                                'latest_filtered_scan': node.latest_scan,
                            },
                            'localization_health': (
                                health.get('localization')
                                if isinstance(health, dict) else None
                            ),
                            'gateway_pose': pose_map_diagnostics(
                                node.latest_grid, gateway_xy,
                            ) if node.latest_grid is not None else None,
                            'gateway_last_fresh_pose': (
                                pose_map_diagnostics(
                                    node.latest_grid, last_pose_xy,
                                ) if node.latest_grid is not None else None
                            ),
                            'ground_truth_world_xy': node.last_truth_xy,
                            'ground_truth_map_pose': (
                                pose_map_diagnostics(
                                    node.latest_grid,
                                    world_to_map_xy(
                                        node.last_truth_xy,
                                        node.map_world_transform,
                                    ),
                                )
                                if (
                                    node.latest_grid is not None
                                    and node.last_truth_xy is not None
                                    and node.map_world_transform is not None
                                ) else None
                            ),
                            'map_world_transform': node.map_world_transform,
                            'tf': node.tf_diagnostics(),
                            'trace_directory': str(diagnostics_directory),
                        }
                        raise RuntimeError(
                            f'{terminal_failure}: {state.get("reason")}; '
                            f'diagnostics={json.dumps(map_diagnostics, sort_keys=True)}'
                        )
                    if (
                        not session_state.goals
                        and time.monotonic() >= first_goal_deadline
                    ):
                        raise TimeoutError(
                            f'no frontier goal was selected within '
                            f'{first_goal_timeout:.0f} s of Start; '
                            f'state={state.get("state")}, '
                            f'reason={state.get("reason")}, '
                            f'waitingForMap={state.get("waitingForMap")}, '
                            f'map_receipts={node.map_receipt_count}, '
                            f'scans={node.raw_scan_count}/{node.scan_count}, '
                            f'trace_directory={diagnostics_directory}'
                        )
                    if (
                        not paused
                        and current_goal is not None
                        and session_state.navigation_state == 'active'
                        and session_state.goal_dispatches
                        and session_state.goal_dispatches[-1]['global_path_matched']
                    ):
                        pause_started = time.monotonic()
                        await session_state.command(socket, 'pause_exploration')
                        await session_state.wait_for(
                            socket,
                            lambda: session_state.exploration.get('state') == 'paused'
                            and session_state.current_goal is None
                            and session_state.navigation_state not in {
                                'pending', 'active', 'canceling',
                            },
                            30.0,
                            'paused exploration with settled Nav2 cancellation',
                        )
                        print(
                            f'[PASS] Pause canceled the active goal in '
                            f'{time.monotonic() - pause_started:.2f} s',
                            flush=True,
                        )
                        await session_state.command(socket, 'resume_exploration')
                        await session_state.wait_for(
                            socket,
                            lambda: session_state.exploration.get('state') == 'running',
                            10.0,
                            'exploration resume',
                        )
                        paused = True
                        print('[PASS] Resume restarted frontier selection', flush=True)
                    if (
                        paused
                        and stop_started is None
                        and should_request_acceptance_stop(
                            distinct_goal_count=len(session_state.goals),
                            successful_goal_count=len(node.goal_accuracy),
                            current_goal_active=(
                                current_goal is not None
                                and session_state.navigation_state == 'active'
                                and session_state.goal_dispatches
                                and session_state.goal_dispatches[-1]['global_path_matched']
                            ),
                            hidden_region_growth=(
                                session_state._hidden_region_progress()
                            ),
                        )
                    ):
                        stop_started = time.monotonic()
                        stop_attempts = int(state.get('attempts', 0))
                        await session_state.command(socket, 'cancel_exploration')
                        print(
                            '[INFO] Stop requested while an exploration goal was active',
                            flush=True,
                        )
                    if stop_started is not None:
                        stopped = (
                            session_state.exploration.get('state') == 'stopped'
                            and session_state.current_goal is None
                            and session_state.navigation_state not in {
                                'pending', 'active', 'canceling',
                            }
                        )
                        if stopped and stopped_since is None:
                            stopped_since = time.monotonic()
                        if stopped_since is not None:
                            if int(session_state.exploration.get('attempts', 0)) != stop_attempts:
                                raise RuntimeError('a new frontier goal was issued after Stop')
                            if time.monotonic() - stopped_since >= 2.0:
                                break
                else:
                    raise TimeoutError('frontier exploration did not reach Stop acceptance')

                stop_latency = (
                    (stopped_since or time.monotonic())
                    - (stop_started or time.monotonic())
                )
                settled_at = stopped_since or time.monotonic()
                stop_failures = post_stop_reference_failures(
                    node.reference_samples,
                    settled_at=settled_at,
                )
                if stop_failures:
                    window_samples = [
                        (stamp, magnitude)
                        for stamp, magnitude in node.reference_samples
                        if settled_at <= stamp <= settled_at + 2.0
                    ]
                    raise RuntimeError(
                        'controller reference Stop acceptance failed: '
                        f'{stop_failures}; window_samples={window_samples}'
                    )
                stop_samples = [
                    magnitude
                    for stamp, magnitude in node.reference_samples
                    if settled_at <= stamp <= settled_at + 2.0
                ]
                if node.collision_samples:
                    raise RuntimeError(
                        f'ground-truth footprint intersected a world collision '
                        f'{node.collision_samples} samples'
                    )
                if not node.truth_received or node.latest_grid is None:
                    raise RuntimeError('missing ground-truth or occupancy-grid observations')

                recent_maps = [
                    grid for stamp, grid in node.map_history if stamp >= start_time
                ]
                max_known = max((grid['known_cells'] for grid in recent_maps), default=0)
                max_free = max((grid['free_cells'] for grid in recent_maps), default=0)
                max_area = max((grid['known_area_m2'] for grid in recent_maps), default=0.0)
                max_free_area = max(
                    (
                        grid['free_cells'] * grid['resolution_m'] ** 2
                        for grid in recent_maps
                    ),
                    default=0.0,
                )
                region_observations = [
                    values
                    for stamp, values in node.hidden_region_history
                    if stamp >= start_time
                ]
                hidden_growth = hidden_region_free_growth(
                    node.hidden_region_baseline_values,
                    region_observations,
                )
                if not hidden_growth['passed']:
                    raise RuntimeError(
                        'the map did not add at least 20 initially unknown '
                        'known-free samples in the predeclared room beyond the '
                        f'partition: {hidden_growth}'
                    )
                if start_truth_xy is None:
                    raise RuntimeError('no ground-truth start pose was available')
                movement = max((
                    math.dist(start_truth_xy, sample['pose'][:2])
                    for sample in node.truth_history
                    if sample['received_monotonic_s'] >= start_time
                ), default=0.0)
                if movement < 0.25:
                    raise RuntimeError(
                        f'robot ground-truth displacement was only {movement:.3f} m'
                    )
                if node.map_world_alignment is None:
                    raise RuntimeError(
                        'no timestamp-aligned map pose and Gazebo ground truth were available'
                    )
                invalid_dispatches = [
                    dispatch for dispatch in session_state.goal_dispatches
                    if (
                        not dispatch['known_free_path']
                        or not dispatch['global_path_matched']
                        or not dispatch['global_path_known_free']
                    )
                ]
                if len(session_state.goal_dispatches) < 2 or invalid_dispatches:
                    raise RuntimeError(
                        'one or more frontier goals lacked a known-free candidate, '
                        'connected route or matching known-free Nav2 path on the map '
                        'captured at goal dispatch: '
                        f'{session_state._goal_dispatch_summaries()}'
                    )
                if not node.goal_accuracy:
                    raise RuntimeError(
                        'no successful frontier goal had measurable ground truth; '
                        f'failures={node.goal_accuracy_failures}'
                    )
                bad_errors = [
                    item for item in node.goal_accuracy if item['error_m'] > options.max_goal_error
                ]
                if bad_errors:
                    raise RuntimeError(
                        f'frontier goal error exceeded {options.max_goal_error:.2f} m: '
                        f'{bad_errors}'
                    )

                await session_state.command(socket, 'save_map')
                yaml_maps = sorted(maps_directory.glob('*.yaml'))
                if not yaml_maps:
                    raise RuntimeError('Save Map acknowledged but no map YAML was written')
                saved = yaml.safe_load(yaml_maps[-1].read_text(encoding='utf-8'))
                image = saved.get('image') if isinstance(saved, dict) else None
                image_path = Path(image) if isinstance(image, str) else None
                if image_path is not None and not image_path.is_absolute():
                    image_path = yaml_maps[-1].parent / image_path
                if image_path is None or not image_path.is_file():
                    raise RuntimeError('saved map YAML does not reference an existing image')

                goal_xy = [
                    (round(point['x'], 2), round(point['y'], 2))
                    for point in session_state.goals
                ]
                goal_errors = [
                    round(item['error_m'], 3) for item in node.goal_accuracy
                ]
                print(
                    '[PASS] Frontier Exploration acceptance: '
                    f'goals={len(session_state.goals)}, '
                    f'goal_xy={goal_xy}, '
                    f'successful_goal_errors_m={goal_errors}, '
                    f'known_cells={baseline["known_cells"]}->{max_known}, '
                    f'free_cells={baseline["free_cells"]}->{max_free}, '
                    f'max_known_area_m2={max_area:.2f}, '
                    f'max_free_area_m2={max_free_area:.2f}, '
                    f'hidden_region_newly_free_samples='
                    f'{hidden_growth["newly_free_samples"]}/'
                    f'{hidden_growth["minimum_samples_required"]}, '
                    f'ground_truth_displacement_m={movement:.2f}, '
                    f'collision_samples={node.collision_samples}, '
                    f'stop_to_settled_s={stop_latency:.2f}, '
                    f'post_stop_reference_samples={len(stop_samples)}, '
                    f'dispatch_routes_checked={len(session_state.goal_dispatches)}, '
                    f'saved_map={yaml_maps[-1]}, '
                    f'diagnostics={diagnostics_directory}',
                    flush=True,
                )
                return 0
    except Exception as error:
        failure_message = f'{type(error).__name__}: {error}'
        raise
    finally:
        if session_state is not None:
            try:
                session_state.write_final_diagnostics(failure_message)
            except Exception as error:
                print(f'[WARN] could not write final diagnostics: {error}', file=sys.stderr)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    """Parse acceptance thresholds and output paths."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--maps-directory', type=Path, required=True)
    parser.add_argument('--diagnostics-directory', type=Path)
    parser.add_argument('--gateway-url', default='http://127.0.0.1:8765/ws')
    parser.add_argument('--readiness-timeout', type=float, default=180.0)
    parser.add_argument('--exploration-timeout', type=float, default=1200.0)
    parser.add_argument('--max-goal-error', type=float, default=0.35)
    options = parser.parse_args()
    if (
        options.readiness_timeout <= 0.0
        or options.exploration_timeout <= 0.0
        or options.max_goal_error <= 0.0
    ):
        parser.error('timeouts and max-goal-error must be positive')
    return options


def main() -> int:
    """Run the frontier acceptance and return a process exit code."""
    options = parse_args()
    if not options.world.is_file():
        print(f'frontier world not found: {options.world}', file=sys.stderr)
        return 2
    try:
        return asyncio.run(run_acceptance(options))
    except Exception as error:
        print(f'[FAIL] Frontier Exploration acceptance: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
