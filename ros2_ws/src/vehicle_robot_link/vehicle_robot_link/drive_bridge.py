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

"""Expose the authenticated drive link as ROS commands, odometry and services."""

import json
import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String, UInt64
from vehicle_operator_interfaces.srv import ConfirmDisarm
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from .drive_link import DEFAULT_SECRET_FILE, PORT, State, read_secret
from .odometry_covariance import planar_covariance
from .navigation_readiness import DRIVE_MAX_AGE_SECONDS, ODOMETRY_MAX_AGE_SECONDS
from .session import DriveSession, PERIOD


POSE_COVARIANCE = planar_covariance([0.05, 0.05, 0.1])
TWIST_COVARIANCE = planar_covariance([0.1, 0.1, 0.2])


class DriveBridge(Node):
    """Connect the robot drive link to ROS velocity and feedback topics."""

    def __init__(self) -> None:
        """Set up the link, topic endpoints and arm/disarm services."""
        super().__init__('drive_bridge')
        host = self.declare_parameter('robot_host', 'orc-k2.local').value
        path = self.declare_parameter('secret_file', DEFAULT_SECRET_FILE).value
        try:
            secret = read_secret(path)
        except (OSError, RuntimeError, ValueError) as exc:
            self.get_logger().error(f'Drive link disabled: {exc}')
            secret = None
        self._link = DriveSession(secret, (host, PORT))
        self._last_odom_times: tuple[int, int] | None = None
        publish_odom = self.declare_parameter('publish_odometry', True).value
        self._odometry = self.create_publisher(Odometry, '/odom', 10) if publish_odom else None
        self._tf = TransformBroadcaster(self) if publish_odom else None
        self._status = self.create_publisher(String, '/robot/drive_state', 1)
        self._shutdown_disarm = self.create_publisher(UInt64, '/robot/drive/disarm_sample_ns', 1)
        self._stop_until = 0.0
        if self.declare_parameter('single_goal', False).value:
            self.create_subscription(Twist, '/cmd_vel_navigation', self._on_command, 1)
            self.create_subscription(Twist, '/cmd_vel_dashboard', self._on_gateway_stop, 1)
        else:
            self.create_subscription(Twist, '/cmd_vel', self._on_command, 1)
            self.create_subscription(String, '/robot/return_home_state', self._on_return_home, 1)
        self.create_subscription(
            Bool, '/robot/drive/auto', self._on_auto,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(Trigger, '/robot/drive/arm', self._arm)
        self.create_service(Trigger, '/robot/drive/disarm', self._disarm)
        self.create_service(ConfirmDisarm, '/robot/drive/confirm_disarm', self._confirm_disarm)
        # A single gateway client orders arm/disarm requests on one DDS writer.
        self.create_service(SetBool, '/robot/drive/set_armed', self._set_armed)
        self.create_service(SetBool, '/robot/drive/set_control_source', self._set_control_source)
        self.create_timer(PERIOD, self._tick)
        if publish_odom:
            # STATE also arrives at 20 Hz, independently phased with the command timer.
            # Drain promptly so a jittering packet need not wait another full period.
            self.create_timer(0.01, self._poll_feedback)
        self.create_timer(0.1, self._publish_status)

    def _on_gateway_stop(self, _: Twist) -> None:
        # Preserve the mux's 0.5 s stop priority without accepting dashboard motion.
        self._stop_until = time.monotonic() + 0.5
        self._link.set_command(0.0, 0.0, 0.0)

    def _on_command(self, message: Twist) -> None:
        if time.monotonic() >= self._stop_until:
            self._link.set_command(message.linear.x, message.linear.y, message.angular.z)

    def _on_auto(self, message: Bool) -> None:
        self._link.set_auto(message.data)

    def _on_return_home(self, message: String) -> None:
        # Return home drives without Auto; ask the firmware to stop it if the
        # IMU or odometry fails. Unreadable state keeps the last request.
        try:
            state = json.loads(message.data)
        except ValueError:
            return
        if isinstance(state, dict) and isinstance(state.get('returning'), bool):
            self._link.set_odom_required(state['returning'])

    def _arm(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        response.success = self._link.arm()
        response.message = 'Arm requested' if response.success else 'Drive is not ready to arm'
        return response

    def _disarm(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        response.success = self._link.disarm()
        response.message = 'Stop requested' if response.success else 'Could not send drive STOP'
        return response

    def _confirm_disarm(self, request, response):
        response.fault_id = request.fault_id
        deadline = self._link.confirm_fault_disarm(request.fault_id)
        response.valid_until_ns = int(deadline * 1e9)
        return response

    def _set_armed(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        return self._arm(request, response) if request.data else self._disarm(request, response)

    def _set_control_source(
        self, request: SetBool.Request, response: SetBool.Response,
    ) -> SetBool.Response:
        if self._link.stop_burst_pending:
            # Only this explicit pre-send refusal may be retried by the gateway.
            response.success = False
            response.message = 'stop_burst_pending'
            return response
        source = 'ps4' if request.data else 'rviz'
        response.success = self._link.set_control_source(source)
        response.message = (
            'Source request sent; wait for firmware status confirmation'
            if response.success else 'Source change requires a fresh disarmed drive link'
        )
        return response

    def _poll_feedback(self) -> None:
        sample = self._link.poll_feedback()
        if sample is not None:
            self._publish_odometry(sample)

    def _tick(self) -> None:
        sample = self._link.tick()
        if sample is not None and self._odometry is not None:
            self._publish_odometry(sample)

    def _publish_status(self) -> None:
        before_ns = time.monotonic_ns()
        status = self._link.status()
        self._status.publish(String(data=json.dumps(status)))
        age = status['state_age_s']
        sample_ns = 0
        if (
            status['linked'] and not status['armed'] and not status['motion_enabled']
            and status['ps4_active'] is False
            and age is not None and 0.0 <= age <= DRIVE_MAX_AGE_SECONDS
        ):
            # Bridge and supervisor share the host monotonic clock. Taking
            # the timestamp before status() gives a conservative sample time.
            sample_ns = max(0, before_ns - math.ceil(age * 1e9))
        self._shutdown_disarm.publish(UInt64(data=sample_ns))

    def _publish_odometry(self, sample: State) -> None:
        message = Odometry()
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        latency_ns = Duration(seconds=self._link.state_latency_s()).nanoseconds
        capture_age = self._link.state_capture_age_s()
        if capture_age is None:
            return
        if capture_age > ODOMETRY_MAX_AGE_SECONDS:
            return
        stamp_ns = max(0, now_ns - latency_ns)
        if self._last_odom_times is not None:
            last_now_ns, last_stamp_ns = self._last_odom_times
            # Start a new timestamp sequence when the ROS clock jumps back.
            if now_ns >= last_now_ns:
                stamp_ns = min(now_ns, max(stamp_ns, last_stamp_ns + 1))
        self._last_odom_times = now_ns, stamp_ns
        message.header.stamp = Time(nanoseconds=stamp_ns, clock_type=now.clock_type).to_msg()
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_footprint'
        message.pose.pose.position.x = sample.x
        message.pose.pose.position.y = sample.y
        message.pose.pose.orientation.z = math.sin(sample.yaw * 0.5)
        message.pose.pose.orientation.w = math.cos(sample.yaw * 0.5)
        message.pose.covariance = POSE_COVARIANCE
        message.twist.twist.linear.x = sample.vx
        message.twist.twist.linear.y = sample.vy
        message.twist.twist.angular.z = sample.wz
        message.twist.covariance = TWIST_COVARIANCE
        self._odometry.publish(message)

        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = message.child_frame_id
        transform.transform.translation.x = sample.x
        transform.transform.translation.y = sample.y
        transform.transform.rotation = message.pose.pose.orientation
        self._tf.sendTransform(transform)

    def close(self) -> None:
        """Stop the robot link before tearing down ROS interfaces."""
        self._link.close()


def main(args: list[str] | None = None) -> None:
    """Run the ROS drive bridge until the process or ROS context shuts down."""
    rclpy.init(args=args)
    node = None
    try:
        node = DriveBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
