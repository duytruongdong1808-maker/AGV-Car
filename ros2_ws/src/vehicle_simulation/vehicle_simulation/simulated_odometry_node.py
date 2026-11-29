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

"""Publish simulation /odom from the two rear wheel joints and IMU gyro Z."""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster
import yaml

from .two_encoder_odometry import rear_encoder_positions, TwoEncoderGyroOdometry


def _stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class SimulatedOdometryNode(Node):
    """Reproduce production odometry input using only E1, E2, and gyro Z."""

    def __init__(self) -> None:
        super().__init__('simulated_two_encoder_odometry')
        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('robot_params_file', '')
        self.declare_parameter('imu_max_age_s', 0.05)
        self.declare_parameter('sample_max_interval_s', 0.1)
        self.declare_parameter('imu_frame_id', 'imu_link')

        params_path = Path(str(self.get_parameter('robot_params_file').value))
        if not params_path.is_file():
            raise ValueError('robot_params_file must name the simulation robot profile')
        with params_path.open(encoding='utf-8') as stream:
            robot_params = yaml.safe_load(stream)
        self._odometry = TwoEncoderGyroOdometry(
            wheel_radius_m=float(robot_params['wheel_radius']),
            wheel_base_x_m=float(robot_params['wheel_base_x']),
            wheel_base_y_m=float(robot_params['wheel_base_y']),
            max_imu_age_s=float(self.get_parameter('imu_max_age_s').value),
            max_sample_interval_s=float(
                self.get_parameter('sample_max_interval_s').value
            ),
        )
        self._imu_frame_id = str(self.get_parameter('imu_frame_id').value)
        self._imu_samples: deque[tuple[float, float]] = deque(maxlen=20)
        self._odom_publisher = self.create_publisher(Odometry, '/odom', 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_state,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Imu, '/imu/data', self._on_imu, qos_profile_sensor_data,
        )

    def _on_imu(self, message: Imu) -> None:
        stamp_s = _stamp_seconds(message.header.stamp)
        value = message.angular_velocity.z
        if (
            message.header.frame_id != self._imu_frame_id
            or stamp_s <= 0.0
            or not math.isfinite(value)
        ):
            self._imu_samples.clear()
            return
        self._imu_samples.append((stamp_s, float(value)))

    def _on_joint_state(self, message: JointState) -> None:
        positions = rear_encoder_positions(message.name, message.position)
        stamp_s = _stamp_seconds(message.header.stamp)
        if positions is None or stamp_s <= 0.0:
            self._odometry.reset_baseline()
            return
        valid_imu = [sample for sample in self._imu_samples if sample[0] <= stamp_s]
        if not valid_imu:
            self._odometry.reset_baseline()
            return
        imu_stamp_s, gyro_z = valid_imu[-1]
        estimate = self._odometry.update(
            positions[0], positions[1], gyro_z, stamp_s, imu_stamp_s,
        )
        if estimate is None:
            return

        stamp = message.header.stamp
        qz = math.sin(estimate.yaw / 2.0)
        qw = math.cos(estimate.yaw / 2.0)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = estimate.x
        odom.pose.pose.position.y = estimate.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = estimate.vx
        odom.twist.twist.linear.y = estimate.vy
        odom.twist.twist.angular.z = estimate.wz
        self._odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = estimate.x
        transform.transform.translation.y = estimate.y
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimulatedOdometryNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
