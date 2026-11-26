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
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

SCRIPT_DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIRECTORY))
from validate_nav_goal import (  # noqa: E402
    NavigationAcceptance,
    _load_world_geometry,
    quaternion_yaw,
)

import yaml  # noqa: E402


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


def world_cell_value(grid: dict[str, Any], x: float, y: float) -> int | None:
    """Look up a world pose in a rotated OccupancyGrid origin."""
    dx, dy = x - grid['origin_x'], y - grid['origin_y']
    cosine, sine = math.cos(grid['origin_yaw']), math.sin(grid['origin_yaw'])
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    column = math.floor(local_x / grid['resolution_m'])
    row = math.floor(local_y / grid['resolution_m'])
    if column < 0 or row < 0 or column >= grid['width'] or row >= grid['height']:
        return None
    return grid['cells'][row * grid['width'] + column]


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


class FrontierProbe(NavigationAcceptance):
    """Observe coverage, goal accuracy, ground-truth collision and stop output."""

    def __init__(self, world_path: Path) -> None:
        """Subscribe to exploration acceptance measurements for one world."""
        super().__init__(0.0, 0.0, 1.0, 0.35, _load_world_geometry(world_path))
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.latest_grid: dict[str, Any] | None = None
        self.scan_count = 0
        self.latest_scan: dict[str, Any] | None = None
        self.map_history: list[tuple[float, dict[str, Any]]] = []
        self.last_truth_xy: tuple[float, float] | None = None
        self.reference_samples: list[tuple[float, float]] = []
        self.goal_accuracy: list[dict[str, float]] = []
        self.create_subscription(OccupancyGrid, '/map', self._map_callback, map_qos)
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

    def _map_callback(self, message) -> None:
        """Save map content and geometry with its local reception time."""
        info = message.info
        origin = info.origin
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
        })
        self.latest_grid = grid
        self.map_history.append((time.monotonic(), grid))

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

    def _reference_callback(self, message) -> None:
        """Record the controller reference magnitude for Stop verification."""
        twist = message.twist
        magnitude = math.sqrt(
            twist.linear.x ** 2 + twist.linear.y ** 2 + twist.angular.z ** 2
        )
        self.reference_samples.append((time.monotonic(), magnitude))


class GatewaySession:
    """Track dashboard gateway state and send acknowledged session commands."""

    def __init__(self, node: FrontierProbe) -> None:
        """Initialize state collected from the WebSocket and ROS node."""
        self.node = node
        self.exploration: dict[str, Any] = {}
        self.snapshot: dict[str, Any] = {}
        self.acks: dict[str, dict[str, Any]] = {}
        self.current_goal: dict[str, float] | None = None
        self.last_goal: dict[str, float] | None = None
        self.goals: list[dict[str, float]] = []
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
                    error = math.dist(
                        (self.last_goal['x'], self.last_goal['y']),
                        self.node.last_truth_xy,
                    )
                    self.node.goal_accuracy.append({
                        'x': self.last_goal['x'],
                        'y': self.last_goal['y'],
                        'error_m': error,
                    })

    async def receive_one(self, socket, timeout: float = 0.1) -> None:
        """Receive one gateway message and spin ROS subscriptions once."""
        import aiohttp

        rclpy = sys.modules['rclpy']
        rclpy.spin_once(self.node, timeout_sec=0.0)
        try:
            frame = await socket.receive(timeout=timeout)
        except asyncio.TimeoutError:
            return
        if frame.type == aiohttp.WSMsgType.TEXT:
            try:
                payload = json.loads(frame.data)
            except json.JSONDecodeError as error:
                raise RuntimeError('gateway sent invalid JSON') from error
            if isinstance(payload, dict):
                self.consume(payload)
        elif frame.type in {
            aiohttp.WSMsgType.CLOSE,
            aiohttp.WSMsgType.CLOSED,
            aiohttp.WSMsgType.ERROR,
        }:
            raise RuntimeError('dashboard WebSocket disconnected')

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

    try:
        node = FrontierProbe(options.world)
        session_state = GatewaySession(node)
        maps_directory = options.maps_directory.expanduser().resolve()
        maps_directory.mkdir(parents=True, exist_ok=True)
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
                baseline = dict(node.latest_grid)
                start_time = time.monotonic()
                await session_state.command(socket, 'start_exploration')
                print('[PASS] gateway accepted Auto Mapping without a manual goal', flush=True)

                paused = False
                pause_started = None
                stop_started = None
                stop_attempts = None
                stopped_since = None
                deadline = start_time + options.exploration_timeout
                while time.monotonic() < deadline:
                    await session_state.receive_one(socket)
                    state = session_state.exploration
                    current_goal = session_state.current_goal
                    if state.get('state') in {'blocked', 'completed', 'failed'}:
                        if len(session_state.goals) < 2:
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
                                'scan_diagnostics': {
                                    'received_count': node.scan_count,
                                    'latest_scan': node.latest_scan,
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
                                'ground_truth_pose': pose_map_diagnostics(
                                    node.latest_grid, node.last_truth_xy,
                                ) if node.latest_grid is not None else None,
                            }
                            raise RuntimeError(
                                'exploration ended before selecting two distinct goals: '
                                f'{state.get("state")}: {state.get("reason")}; '
                                f'diagnostics={json.dumps(map_diagnostics, sort_keys=True)}'
                            )
                    if not paused and current_goal is not None:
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
                        and len(session_state.goals) >= 2
                        and node.goal_accuracy
                        and current_goal is not None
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
                stop_samples = [
                    magnitude
                    for stamp, magnitude in node.reference_samples
                    if stamp >= stopped_since
                ]
                if not stop_samples:
                    raise RuntimeError('no controller-reference samples were observed after Stop')
                if stop_samples and stop_samples[-1] > 1e-3:
                    raise RuntimeError(
                        f'controller reference after Stop was not zero: {stop_samples[-1]:.4f}'
                    )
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
                max_area = max((grid['known_area_m2'] for grid in recent_maps), default=0.0)
                if max_known <= baseline['known_cells']:
                    raise RuntimeError(
                        'the occupancy map did not expand into additional known cells'
                    )
                for goal in session_state.goals:
                    value = world_cell_value(node.latest_grid, goal['x'], goal['y'])
                    if value != 0:
                        raise RuntimeError(
                            f'frontier goal ({goal["x"]:.2f}, {goal["y"]:.2f}) '
                            f'is not in a known-free cell (value={value})'
                        )
                if not node.goal_accuracy:
                    raise RuntimeError('no successful frontier goal had measurable ground truth')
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
                    f'max_known_area_m2={max_area:.2f}, '
                    f'collision_samples={node.collision_samples}, '
                    f'stop_to_settled_s={stop_latency:.2f}, '
                    f'post_stop_reference_samples={len(stop_samples)}, '
                    f'saved_map={yaml_maps[-1]}',
                    flush=True,
                )
                return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_args() -> argparse.Namespace:
    """Parse acceptance thresholds and output paths."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--maps-directory', type=Path, required=True)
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
