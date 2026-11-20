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
Cancel Nav2 goals while AMCL reports an uncertain pose.

Driving on a pose AMCL itself doubts can take the robot anywhere. When the
pose spread stays above the limits for hold_s, every navigate_to_pose goal is
cancelled; Nav2 then stops the robot. New goals are rejected by the same
check until the pose recovers.
"""

import json

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from localization_policy import LocalizationPolicy
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class LocalizationGuard(Node):

    def __init__(self) -> None:
        super().__init__('localization_guard')
        self._policy = LocalizationPolicy(
            float(self.declare_parameter('max_xy_std_m', 0.5).value),
            float(self.declare_parameter('max_yaw_std_rad', 0.4).value),
            float(self.declare_parameter('hold_s', 1.0).value),
        )
        action = self.declare_parameter('action', '/navigate_to_pose').value
        self._cancel = self.create_client(CancelGoal, f'{action}/_action/cancel_goal')
        self._state = self.create_publisher(
            String, '/localization_guard/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, 10)
        self._publish(0.0, 0.0)

    def _on_pose(self, message: PoseWithCovarianceStamped) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        tripped = self._policy.update(now, message.pose.covariance)
        xy, yaw = self._policy.spread(message.pose.covariance)
        if tripped or self._policy.lost:
            self._cancel_all()
        if tripped:
            self.get_logger().error(
                f'Localization uncertain (xy std {xy:.2f} m, yaw std {yaw:.2f} rad): '
                'cancelling navigation goals')
        self._publish(xy, yaw)

    def _cancel_all(self) -> None:
        if not self._cancel.service_is_ready():
            self.get_logger().warning('Nav2 cancel service unavailable', throttle_duration_sec=5.0)
            return
        # A zero goal id and zero stamp cancels every goal on the server.
        self._cancel.call_async(CancelGoal.Request())

    def _publish(self, xy: float, yaw: float) -> None:
        self._state.publish(String(data=json.dumps({
            'lost': self._policy.lost, 'xy_std_m': round(xy, 3), 'yaw_std_rad': round(yaw, 3),
        })))


def main() -> None:
    rclpy.init()
    node = LocalizationGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - SIGINT can invalidate the context mid-spin
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
