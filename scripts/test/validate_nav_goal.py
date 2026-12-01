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

"""Send a Nav2 goal and verify final pose and collision-free ground truth."""

from __future__ import annotations

import argparse
import importlib.util
import math
import os
import sys
import time
from pathlib import Path

import yaml
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


SAFETY_MARGIN = 0.02


def _robot_params_path() -> Path:
    try:
        from ament_index_python.packages import PackageNotFoundError
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        return Path(__file__).resolve().parents[2] / 'config' / 'robot' / 'robot_params.yaml'

    try:
        share = get_package_share_directory('vehicle_description')
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[2] / 'config' / 'robot' / 'robot_params.yaml'
    return Path(share) / 'config' / 'robot' / 'robot_params.yaml'


def _load_robot_params() -> dict[str, float]:
    path = _robot_params_path()
    params = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(params, dict):
        raise ValueError(f'{path} must contain a flat robot parameter mapping')
    return params


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _world_path() -> Path:
    """Resolve the world used by the running acceptance stack."""

    candidates: list[Path] = []
    configured = os.environ.get("VEHICLE_TEST_WORLD")
    if configured:
        candidates.append(Path(configured))

    try:
        from ament_index_python.packages import PackageNotFoundError
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        pass
    else:
        try:
            candidates.append(
                Path(get_package_share_directory("vehicle_simulation"))
                / "worlds"
                / "test_world.sdf"
            )
        except PackageNotFoundError:
            pass

    candidates.append(
        _repo_root() / "ros2_ws" / "src" / "vehicle_simulation" / "worlds" / "test_world.sdf"
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    searched = ", ".join(str(candidate) for candidate in candidates)
    raise FileNotFoundError(f"test_world.sdf not found; searched: {searched}")


def _load_world_geometry(world_path: Path):
    """Load the shared stdlib parser from the source checkout."""

    parser_path = _repo_root() / "tools" / "simulation" / "sdf_geometry.py"
    if not parser_path.is_file():
        raise FileNotFoundError(f"SDF parser not found at {parser_path}")
    spec = importlib.util.spec_from_file_location("vehicle_sdf_geometry", parser_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"unable to load SDF parser from {parser_path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.parse_world_geometry(world_path)


ROBOT_PARAMS = _load_robot_params()
# Match Nav2's injected footprint rather than only the lower chassis.  The
# estimate includes the conveyor's forward overhang and the mecanum-wheel
# envelope, so ground-truth acceptance cannot approve a goal that clips the
# load while its base box remains clear.
VEHICLE_HALF_LENGTH = float(ROBOT_PARAMS['footprint_half_length'])
VEHICLE_HALF_WIDTH = float(ROBOT_PARAMS['footprint_half_width'])


def quaternion_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _footprint_intersects_box(
    x: float,
    y: float,
    yaw: float,
    obstacle_x: float,
    obstacle_y: float,
    obstacle_half_x: float,
    obstacle_half_y: float,
) -> bool:
    """Test the robot rectangle against a box expanded by the safety margin."""

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    dx = obstacle_x - x
    dy = obstacle_y - y
    obstacle_half_x += SAFETY_MARGIN
    obstacle_half_y += SAFETY_MARGIN

    for axis_x, axis_y in (
        (1.0, 0.0),
        (0.0, 1.0),
        (cos_yaw, sin_yaw),
        (-sin_yaw, cos_yaw),
    ):
        robot_radius = (
            VEHICLE_HALF_LENGTH * abs(axis_x * cos_yaw + axis_y * sin_yaw)
            + VEHICLE_HALF_WIDTH * abs(-axis_x * sin_yaw + axis_y * cos_yaw)
        )
        obstacle_radius = (
            obstacle_half_x * abs(axis_x) + obstacle_half_y * abs(axis_y)
        )
        if abs(dx * axis_x + dy * axis_y) > robot_radius + obstacle_radius:
            return False
    return True


class NavigationAcceptance(Node):
    def __init__(
        self,
        goal_x: float,
        goal_y: float,
        timeout: float,
        max_error: float,
        world_geometry,
        dynamic_obstacle_topic: str | None = None,
        dynamic_obstacle_size: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        super().__init__('navigation_acceptance')
        self.goal_x = goal_x
        self.goal_y = goal_y
        self.timeout = timeout
        self.max_error = max_error
        self.obstacles = tuple(
            (box.x, box.y, box.size_x, box.size_y)
            for box in world_geometry.obstacles
        )
        self.room_bounds = world_geometry.room_bounds()
        self.action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.truth_received = False
        self.collision = False
        self.collision_samples = 0
        self.collision_pose: tuple[float, float, float] | None = None

        # A moving obstacle cannot be described by the static SDF box list: the
        # parser would freeze it at its spawn pose and then wave the robot
        # through wherever it actually is. Its live pose arrives on its own
        # ground-truth odometry instead, and the clearance check below uses
        # whatever was last received.
        self.dynamic_obstacle_size = dynamic_obstacle_size
        self.dynamic_obstacle_xy: tuple[float, float] | None = None
        self.dynamic_obstacle_seen = False
        self.dynamic_obstacle_required = dynamic_obstacle_topic is not None
        self.min_dynamic_clearance = float('inf')
        if dynamic_obstacle_topic is not None:
            self.create_subscription(
                Odometry, dynamic_obstacle_topic, self._dynamic_callback, 10
            )

        self.create_subscription(Odometry, '/ground_truth/odom', self._truth_callback, 10)

    def _dynamic_callback(self, message: Odometry) -> None:
        self.dynamic_obstacle_seen = True
        self.dynamic_obstacle_xy = (
            message.pose.pose.position.x,
            message.pose.pose.position.y,
        )

    def _truth_callback(self, message: Odometry) -> None:
        pose = message.pose.pose
        yaw = quaternion_yaw(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self.truth_received = True
        c = abs(math.cos(yaw))
        s = abs(math.sin(yaw))
        # The room wall check uses the yaw-aware footprint projection. Obstacle
        # boxes use the oriented footprint directly to avoid false collisions
        # from overlapping AABBs at non-zero yaw.
        half_x = c * VEHICLE_HALF_LENGTH + s * VEHICLE_HALF_WIDTH + SAFETY_MARGIN
        half_y = s * VEHICLE_HALF_LENGTH + c * VEHICLE_HALF_WIDTH + SAFETY_MARGIN
        x = pose.position.x
        y = pose.position.y

        hit = (
            x - half_x <= self.room_bounds.min_x
            or x + half_x >= self.room_bounds.max_x
            or y - half_y <= self.room_bounds.min_y
            or y + half_y >= self.room_bounds.max_y
        )
        if not hit:
            hit = any(
                _footprint_intersects_box(
                    x,
                    y,
                    yaw,
                    obstacle_x,
                    obstacle_y,
                    obstacle_width / 2.0,
                    obstacle_height / 2.0,
                )
                for obstacle_x, obstacle_y, obstacle_width, obstacle_height in self.obstacles
            )
        if not hit and self.dynamic_obstacle_xy is not None:
            obstacle_x, obstacle_y = self.dynamic_obstacle_xy
            obstacle_half_x = self.dynamic_obstacle_size[0] / 2.0
            obstacle_half_y = self.dynamic_obstacle_size[1] / 2.0
            gap_x = abs(x - obstacle_x) - (obstacle_half_x + half_x)
            gap_y = abs(y - obstacle_y) - (obstacle_half_y + half_y)
            # Separation on either axis is enough to clear an axis-aligned box;
            # the larger gap is therefore the honest clearance figure.
            self.min_dynamic_clearance = min(
                self.min_dynamic_clearance, max(gap_x, gap_y)
            )
            hit = gap_x < 0.0 and gap_y < 0.0

        if hit and not self.collision:
            self.collision_pose = (x, y, yaw)
        if hit:
            self.collision_samples += 1
        self.collision = self.collision or hit

    def _wait_for_future(self, future, deadline: float):
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result() if future.done() else None

    def _goal_message(self) -> NavigateToPose.Goal:
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = self.goal_x
        pose.pose.position.y = self.goal_y
        pose.pose.orientation.w = 1.0
        goal = NavigateToPose.Goal()
        goal.pose = pose
        return goal

    def run(self) -> int:
        deadline = time.monotonic() + self.timeout
        if not self.action_client.wait_for_server(timeout_sec=min(15.0, self.timeout)):
            print('[FAIL] /navigate_to_pose action server not available', file=sys.stderr)
            return 1

        send_future = self.action_client.send_goal_async(self._goal_message())
        goal_handle = self._wait_for_future(send_future, deadline)
        if goal_handle is None or not goal_handle.accepted:
            print('[FAIL] Nav2 rejected the goal', file=sys.stderr)
            return 1

        result_future = goal_handle.get_result_async()
        result = self._wait_for_future(result_future, deadline)
        if result is None:
            goal_handle.cancel_goal_async()
            print('[FAIL] Nav2 goal timed out', file=sys.stderr)
            return 1
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            print(f'[FAIL] Nav2 returned status {result.status}', file=sys.stderr)
            return 1

        tf_deadline = min(deadline, time.monotonic() + 5.0)
        transform = None
        while time.monotonic() < tf_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map', 'base_footprint', Time()
                )
                break
            except Exception:
                pass
        if transform is None:
            print('[FAIL] final map -> base_footprint transform unavailable', file=sys.stderr)
            return 1

        final_x = transform.transform.translation.x
        final_y = transform.transform.translation.y
        error = math.hypot(final_x - self.goal_x, final_y - self.goal_y)
        if not self.truth_received:
            print('[FAIL] no /ground_truth/odom samples received', file=sys.stderr)
            return 1
        if self.dynamic_obstacle_required and not self.dynamic_obstacle_seen:
            print(
                '[FAIL] no samples from the moving obstacle; dynamic avoidance '
                'was never actually exercised',
                file=sys.stderr,
            )
            return 1
        if self.collision:
            x, y, yaw = self.collision_pose or (float('nan'), float('nan'), float('nan'))
            print(
                f'[FAIL] collision envelope entered at x={x:.3f}, y={y:.3f}, '
                f'yaw={yaw:.3f} rad; '
                f'collision samples={self.collision_samples}',
                file=sys.stderr,
            )
            return 1
        if error > self.max_error:
            print(
                f'[FAIL] final error {error:.3f} m exceeds {self.max_error:.3f} m',
                file=sys.stderr,
            )
            return 1
        print(
            f'[PASS] goal ({self.goal_x:.2f}, {self.goal_y:.2f}) SUCCEEDED; '
            f'final ({final_x:.3f}, {final_y:.3f}), error={error:.3f} m; '
            f'ground-truth collision samples={self.collision_samples}'
        )
        if self.dynamic_obstacle_seen:
            print(
                f'[PASS] closest approach to the moving obstacle: '
                f'{self.min_dynamic_clearance:.3f} m'
            )
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument('--goal-x', type=float, required=True)
    parser.add_argument('--goal-y', type=float, required=True)
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--max-error', type=float, default=0.35)
    parser.add_argument(
        '--dynamic-obstacle-topic',
        default=None,
        help='Ground-truth Odometry topic of a moving obstacle to keep clear of.',
    )
    parser.add_argument(
        '--dynamic-obstacle-size',
        nargs=2,
        type=float,
        metavar=('SIZE_X', 'SIZE_Y'),
        default=(0.0, 0.0),
        help='Footprint of that obstacle in metres.',
    )
    return parser.parse_args()


def main() -> int:
    options = parse_args()
    if options.timeout <= 0 or options.max_error <= 0:
        print('timeout and max-error must be positive', file=sys.stderr)
        return 2
    try:
        world_geometry = _load_world_geometry(_world_path())
    except (FileNotFoundError, ImportError, OSError, ValueError) as exc:
        print(f'world geometry unavailable: {exc}', file=sys.stderr)
        return 2
    rclpy.init()
    node = NavigationAcceptance(
        options.goal_x,
        options.goal_y,
        options.timeout,
        options.max_error,
        world_geometry,
        options.dynamic_obstacle_topic,
        tuple(options.dynamic_obstacle_size),
    )
    try:
        return node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
