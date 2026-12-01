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

"""
Fail-fast readiness gate for the simulated and Wi-Fi connected robot stacks.

The gate exits zero only after the drivetrain, lidar and transform chain are
usable. In localization mode it also publishes the configured initial pose so
AMCL can establish map -> odom before Nav2 is activated. A steady-clock
deadline keeps the timeout meaningful even while the simulation clock is
starting.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from readiness_policy import ScanFreshness
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


CONTROLLER_QUERY_TIMEOUT_SECONDS = 1.0


class ReadinessGate(Node):
    """Observe startup dependencies and terminate with a useful status."""

    def __init__(
        self,
        mode: str,
        timeout: float,
        initial_pose_x: float,
        initial_pose_y: float,
        initial_pose_yaw: float,
        wait_for_initial_pose: bool = False,
    ) -> None:
        super().__init__('readiness_gate')
        self.mode = mode
        self.require_controllers = not mode.startswith('real_')
        self.wait_for_initial_pose = wait_for_initial_pose
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError('readiness timeout must be finite and non-negative')
        self.deadline = time.monotonic() + timeout if timeout else None
        self.initial_pose = (
            initial_pose_x,
            initial_pose_y,
            initial_pose_yaw,
        )
        self.exit_code: int | None = None
        self.scan_freshness = ScanFreshness()
        self.map_received = False
        self.controllers_active = not self.require_controllers
        self.amcl_active = False
        self._controller_future = None
        self._controller_requested_at: float | None = None
        self._amcl_future = None
        self._last_missing: tuple[str, ...] = ()
        self._last_pose_publish = 0.0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        self.create_subscription(
            LaserScan,
            '/scan',
            self._scan_callback,
            qos_profile_sensor_data,
        )
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_callback, map_qos)

        self.controller_client = self.create_client(
            ListControllers, '/controller_manager/list_controllers'
        )
        self.amcl_state_client = self.create_client(GetState, '/amcl/get_state')
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )

        # A steady timer prevents a missing /clock from making the deadline
        # meaningless. The node still honours use_sim_time for message stamps.
        self.create_timer(
            0.2,
            self._check,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            f'Readiness gate started: mode={mode}, timeout={timeout:.1f}s'
        )

    def _scan_callback(self, message: LaserScan) -> None:
        self.scan_freshness.observe(
            time.monotonic(),
            message.ranges,
            message.angle_min,
            message.angle_max,
            message.angle_increment,
            message.range_min,
            message.range_max,
        )

    def _map_callback(self, _message: OccupancyGrid) -> None:
        self.map_received = True

    def _check_controller(self) -> None:
        now = time.monotonic()
        if self._controller_future is not None:
            if not self._controller_future.done():
                requested_at = self._controller_requested_at
                if (requested_at is None
                        or now - requested_at < CONTROLLER_QUERY_TIMEOUT_SECONDS):
                    return
                self.controller_client.remove_pending_request(self._controller_future)
            else:
                try:
                    response = self._controller_future.result()
                    active = {
                        controller.name
                        for controller in response.controller
                        if controller.state == 'active'
                    }
                    required = {'joint_state_broadcaster', 'mecanum_drive_controller'}
                    self.controllers_active = required.issubset(active)
                except Exception as exc:  # pragma: no cover - middleware failure path
                    self.get_logger().warning(f'controller query failed: {exc}')
            self._controller_future = None
            self._controller_requested_at = None

        if self._controller_future is None and self.controller_client.service_is_ready():
            self._controller_future = self.controller_client.call_async(
                ListControllers.Request()
            )
            self._controller_requested_at = now

    def _check_amcl(self) -> None:
        if self._amcl_future is not None:
            if not self._amcl_future.done():
                return
            try:
                response = self._amcl_future.result()
                self.amcl_active = (
                    response.current_state.id == State.PRIMARY_STATE_ACTIVE
                )
            except Exception as exc:  # pragma: no cover - middleware failure path
                self.get_logger().warning(f'AMCL state query failed: {exc}')
            self._amcl_future = None

        if self._amcl_future is None and self.amcl_state_client.service_is_ready():
            self._amcl_future = self.amcl_state_client.call_async(GetState.Request())

    def _can_transform(self, target: str, source: str) -> bool:
        try:
            return self.tf_buffer.can_transform(
                target,
                source,
                Time(),
                timeout=Duration(seconds=0.02),
            )
        except Exception:  # TF may be unavailable while a node is starting.
            return False

    def _publish_initial_pose(self) -> None:
        now = time.monotonic()
        if now - self._last_pose_publish < 0.5:
            return
        try:
            odom_transform = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', Time(),
            )
        except Exception:  # TF may briefly lag the simulation clock.
            return
        self._last_pose_publish = now
        x, y, yaw = self.initial_pose
        message = PoseWithCovarianceStamped()
        message.header.stamp = odom_transform.header.stamp
        message.header.frame_id = 'map'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.05
        message.pose.covariance[7] = 0.05
        message.pose.covariance[35] = 0.10
        self.initial_pose_publisher.publish(message)

    def _missing_requirements(self) -> list[str]:
        missing: list[str] = []
        if self.require_controllers and not self.controllers_active:
            missing.append('active controllers')
        if not self.scan_freshness.is_fresh(time.monotonic()):
            missing.append('/scan data (missing, stale, or unusable)')
        if self.require_controllers and not self._can_transform(
            'base_footprint', 'base_link'
        ):
            missing.append('TF base_footprint -> base_link')
        if not self._can_transform('base_footprint', 'lidar_link'):
            missing.append('TF base_footprint -> lidar_link')
        if not self._can_transform('odom', 'base_footprint'):
            missing.append('TF odom -> base_footprint')
        if not self.map_received:
            missing.append('/map data')
        if self.mode in ('localization', 'real_localization'):
            if not self.amcl_active:
                missing.append('AMCL active lifecycle state')
            if (self.mode == 'localization' and not self.wait_for_initial_pose
                    and self.map_received and self.amcl_active):
                self._publish_initial_pose()
        if not self._can_transform('map', 'odom'):
            missing.append('TF map -> odom')
        return missing

    def _check(self) -> None:
        if self.exit_code is not None:
            return
        if self.require_controllers:
            self._check_controller()
        if self.mode in ('localization', 'real_localization'):
            self._check_amcl()

        missing = self._missing_requirements()
        missing_tuple = tuple(missing)
        if missing_tuple != self._last_missing:
            self._last_missing = missing_tuple
            if missing:
                self.get_logger().info('Waiting for: ' + ', '.join(missing))

        if not missing:
            self.exit_code = 0
            self.get_logger().info('Readiness gate passed; starting Nav2.')
            rclpy.shutdown()
            return

        if self.deadline is not None and time.monotonic() >= self.deadline:
            self.exit_code = 1
            self.get_logger().error(
                'Readiness gate timed out. Missing: ' + ', '.join(missing)
            )
            rclpy.shutdown()


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=(
        'mapping', 'localization', 'real_mapping', 'real_localization',
    ), required=True)
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--initial-pose-x', type=float, default=0.0)
    parser.add_argument('--initial-pose-y', type=float, default=-1.0)
    parser.add_argument('--initial-pose-yaw', type=float, default=0.0)
    parser.add_argument(
        '--wait-for-initial-pose', action='store_true',
        help='do not publish a default pose; wait for a pose estimate from RViz or a client',
    )
    parsed, _unknown = parser.parse_known_args(argv)
    return parsed


def main(argv: list[str] | None = None) -> int:
    options = _parse_args(argv)
    rclpy.init(args=argv)
    node = ReadinessGate(
        options.mode,
        options.timeout,
        options.initial_pose_x,
        options.initial_pose_y,
        options.initial_pose_yaw,
        wait_for_initial_pose=options.wait_for_initial_pose,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.exit_code = 130
    finally:
        exit_code = node.exit_code if node.exit_code is not None else 1
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
