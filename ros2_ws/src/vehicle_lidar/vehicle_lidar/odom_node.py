"""Publish ORC measured encoder/gyro telemetry as /odom and odom TF."""

from concurrent.futures import ThreadPoolExecutor
import math
import time

from .odometry import (
    fetch_status, hardware_status_message, planar_covariance, validate_odometry,
    validate_telemetry_url, yaw_quaternion,
)


def main(args=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.duration import Duration
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    class OrcOdometryNode(Node):
        def __init__(self):
            super().__init__("orc_odometry_node")
            self.declare_parameter("telemetry_url", "http://orc-k2.local/status")
            self.declare_parameter("poll_hz", 10.0)
            self.declare_parameter("request_timeout_s", 0.5)
            self.declare_parameter("max_sample_age_s", 0.5)
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("base_frame", "base_footprint")
            self.declare_parameter("publish_odometry", True)
            self.declare_parameter("publish_tf", True)
            self.declare_parameter("publish_hardware_status", True)
            self.declare_parameter("pose_variances", [0.05, 0.05, 0.1])
            self.declare_parameter("twist_variances", [0.1, 0.1, 0.2])
            if self.get_parameter("use_sim_time").value:
                raise ValueError("ORC HTTP odometry requires use_sim_time=false")
            self.url = validate_telemetry_url(self.get_parameter("telemetry_url").value)
            rate = float(self.get_parameter("poll_hz").value)
            self.timeout = float(self.get_parameter("request_timeout_s").value)
            self.max_age = float(self.get_parameter("max_sample_age_s").value)
            if any(not math.isfinite(v) or v <= 0 for v in (rate, self.timeout, self.max_age)):
                raise ValueError("Polling rate, timeout and maximum sample age must be positive")
            self.odom_frame = self.get_parameter("odom_frame").value
            self.base_frame = self.get_parameter("base_frame").value
            if not self.odom_frame or not self.base_frame or self.odom_frame == self.base_frame:
                raise ValueError("Odometry and base frames must be non-empty and distinct")
            self.pose_cov = planar_covariance(self.get_parameter("pose_variances").value)
            self.twist_cov = planar_covariance(self.get_parameter("twist_variances").value)
            publish_odometry = self.get_parameter("publish_odometry").value
            self.publisher = (self.create_publisher(Odometry, "/odom", 10)
                              if publish_odometry else None)
            self.health_publisher = (self.create_publisher(String, "/robot/hardware_status", 1)
                                     if self.get_parameter("publish_hardware_status").value
                                     else None)
            self.broadcaster = (TransformBroadcaster(self)
                                if publish_odometry and self.get_parameter("publish_tf").value
                                else None)
            self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="orc-telemetry")
            self.pending = None
            self.next_poll = 0.0
            self.period = 1.0 / rate
            self.last_error = None
            self.create_timer(min(self.period, 0.02), self.poll,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            telemetry = "odometry telemetry" if publish_odometry else "hardware status"
            self.get_logger().info(f"Waiting for valid ORC {telemetry} at {self.url}")

        def poll(self):
            if self.pending is not None and self.pending.done():
                try:
                    status, acquired = self.pending.result()
                    age = time.monotonic() - acquired
                    if self.health_publisher:
                        data = hardware_status_message(status, age)
                        if data is not None:
                            self.health_publisher.publish(String(data=data))
                    if self.publisher:
                        sample = validate_odometry(status, acquired)
                        if not 0 <= age <= self.max_age:
                            raise ValueError(f"Telemetry sample is too old ({age:.3f}s)")
                        self.publish_sample(sample, age)
                    if self.last_error:
                        self.get_logger().info("ORC odometry telemetry recovered")
                    self.last_error = None
                except Exception as error:
                    detail = str(error)
                    if detail != self.last_error:
                        self.get_logger().warning(f"Odometry unavailable: {detail}")
                    self.last_error = detail
                self.pending = None
            if self.pending is None and time.monotonic() >= self.next_poll:
                self.next_poll = time.monotonic() + self.period
                self.pending = self.worker.submit(fetch_status, self.url, self.timeout)

        def publish_sample(self, sample, age):
            stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
            message = Odometry()
            message.header.stamp = stamp
            message.header.frame_id = self.odom_frame
            message.child_frame_id = self.base_frame
            message.pose.pose.position.x = sample.x
            message.pose.pose.position.y = sample.y
            z, w = yaw_quaternion(sample.yaw)
            message.pose.pose.orientation.z = z
            message.pose.pose.orientation.w = w
            message.pose.covariance = self.pose_cov
            message.twist.twist.linear.x = sample.vx
            message.twist.twist.linear.y = sample.vy
            message.twist.twist.angular.z = sample.wz
            message.twist.covariance = self.twist_cov
            self.publisher.publish(message)
            if self.broadcaster:
                transform = TransformStamped()
                transform.header = message.header
                transform.child_frame_id = self.base_frame
                transform.transform.translation.x = sample.x
                transform.transform.translation.y = sample.y
                transform.transform.rotation = message.pose.pose.orientation
                self.broadcaster.sendTransform(transform)

        def close(self):
            self.worker.shutdown(wait=True, cancel_futures=True)

    rclpy.init(args=args)
    node = None
    try:
        node = OrcOdometryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
