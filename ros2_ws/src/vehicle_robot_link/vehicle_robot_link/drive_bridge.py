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
import struct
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
from .usb_transport import UsbIpcTransport, UsbTransportError
from .usb_guard import UsbDriveGuard, UsbGuardState, valid_motion_readiness


POSE_COVARIANCE = planar_covariance([0.05, 0.05, 0.1])
TWIST_COVARIANCE = planar_covariance([0.1, 0.1, 0.2])


class DriveBridge(Node):
    """Connect the robot drive link to ROS velocity and feedback topics."""

    def __init__(self) -> None:
        """Set up the link, topic endpoints and arm/disarm services."""
        super().__init__('drive_bridge')
        transport_mode = str(self.declare_parameter('transport', 'udp').value)
        if transport_mode not in {'udp', 'usb_only'}:
            raise ValueError("transport must be 'udp' or 'usb_only'")
        self._observe_only = (
            bool(self.declare_parameter('observe_only', True).value)
            if transport_mode == 'usb_only' else False
        )
        host = self.declare_parameter('robot_host', 'orc-k2.local').value
        path = self.declare_parameter('secret_file', DEFAULT_SECRET_FILE).value
        try:
            secret = read_secret(path)
        except (OSError, RuntimeError, ValueError) as exc:
            self.get_logger().error(f'Drive link disabled: {exc}')
            secret = None
        self._usb_transport = None
        self._usb_error = None
        if transport_mode == 'usb_only' and secret is not None:
            socket_path = str(self.declare_parameter(
                'usb_socket_path', '/tmp/agv/full-usb.sock',
            ).value)
            try:
                self._usb_transport = UsbIpcTransport(
                    secret, socket_path, observe_only=self._observe_only,
                )
            except UsbTransportError as exc:
                self._usb_error = str(exc)
                self.get_logger().error(f'Full USB drive link disabled: {exc}')
        # A failed USB setup must never fall through to the legacy UDP path.
        session_secret = secret if transport_mode == 'udp' or self._usb_transport else None
        if self._usb_transport is not None:
            self._link = DriveSession(
                session_secret, (host, PORT), transport=self._usb_transport,
                observe_only=self._observe_only, require_auto_for_motion=True,
            )
        else:
            # Preserve the established constructor/API in Wi-Fi and disabled
            # modes. usb_only still cannot fall back: session_secret is None
            # unless the authenticated local USB transport was opened above.
            self._link = DriveSession(session_secret, (host, PORT))
        self._transport_mode = transport_mode
        self._usb_guard = (
            UsbDriveGuard(observe_only=self._observe_only)
            if transport_mode == 'usb_only' else None
        )
        self._usb_motion_readiness = None
        self._last_odom_times: tuple[int, int] | None = None
        self._last_odom_key: tuple[int, int] | None = None
        publish_odom = self.declare_parameter('publish_odometry', True).value
        self._odometry = self.create_publisher(Odometry, '/odom', 10) if publish_odom else None
        self._tf = TransformBroadcaster(self) if publish_odom else None
        self._status = self.create_publisher(String, '/robot/drive_state', 1)
        self._shutdown_disarm = self.create_publisher(UInt64, '/robot/drive/disarm_sample_ns', 1)
        self._usb_scan = None
        self._usb_hardware = None
        self._usb_diagnostics = None
        self._usb_scan_reassembler = None
        self._usb_scan_received_ns = None
        self._usb_scan_boot_id = None
        self._usb_scan_seq = None
        self._usb_scan_published = 0
        self._usb_scan_rejections = 0
        self._usb_scan_gaps = 0
        self._usb_scan_last_received_ns = None
        self._usb_hardware_last_received_ns = None
        self._usb_reassembly_rejections = 0
        self._usb_hardware_rejections = 0
        if transport_mode == 'usb_only':
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import LaserScan
            from vehicle_lidar.usb_wire import ScanReassembler

            self.declare_parameter('frame_id', 'lidar_link')
            self.declare_parameter('mirror_scan', False)
            self.declare_parameter('mirror_scan_left_right', False)
            self.declare_parameter('range_min_m', 0.0)
            self.declare_parameter('range_max_m', 16.383)
            self.declare_parameter('latency_compensation_s', 0.0)
            self.declare_parameter('max_scan_age_s', 1.0)
            self._usb_frame_id = str(self.get_parameter('frame_id').value)
            self._usb_mirror_scan = bool(self.get_parameter('mirror_scan').value)
            self._usb_mirror_scan_left_right = bool(
                self.get_parameter('mirror_scan_left_right').value
            )
            self._usb_range_min = float(self.get_parameter('range_min_m').value)
            self._usb_range_max = float(self.get_parameter('range_max_m').value)
            self._usb_latency = float(self.get_parameter('latency_compensation_s').value)
            self._usb_max_scan_age = float(self.get_parameter('max_scan_age_s').value)
            if (not math.isfinite(self._usb_range_min) or self._usb_range_min < 0.0
                    or not math.isfinite(self._usb_range_max)
                    or self._usb_range_max <= self._usb_range_min):
                raise ValueError('USB scan range limits are invalid')
            if not math.isfinite(self._usb_latency) or self._usb_latency < 0.0:
                raise ValueError('latency_compensation_s must be finite and non-negative')
            if not math.isfinite(self._usb_max_scan_age) or self._usb_max_scan_age <= 0.0:
                raise ValueError('max_scan_age_s must be finite and positive')
            self._usb_scan = self.create_publisher(
                LaserScan, '/scan_raw', qos_profile_sensor_data,
            )
            self._usb_hardware = self.create_publisher(String, '/robot/hardware_status', 1)
            self._usb_diagnostics = self.create_publisher(String, '/robot/usb_diagnostics', 1)
            self._usb_scan_reassembler = ScanReassembler()
            self.create_subscription(
                String, '/robot/navigation/lifecycle_readiness',
                self._on_navigation_readiness, 1,
            )
        self._stop_until = 0.0
        if self.declare_parameter('single_goal', False).value:
            self.create_subscription(Twist, '/cmd_vel_navigation', self._on_command, 1)
            self.create_subscription(Twist, '/cmd_vel_dashboard', self._on_gateway_stop, 1)
        else:
            self.create_subscription(Twist, '/cmd_vel', self._on_command, 1)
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
        if self._usb_guard is not None:
            self._usb_guard.request_stop(now=time.monotonic())
        self._link.set_command(0.0, 0.0, 0.0)
        if self._usb_guard is not None:
            self._link.disarm()

    def _on_command(self, message: Twist) -> None:
        if time.monotonic() >= self._stop_until:
            command = (message.linear.x, message.linear.y, message.angular.z)
            if self._usb_guard is not None:
                now = time.monotonic()
                previous_guard_state = self._usb_guard.state
                status = self._refresh_usb_guard(now)
                motion_ready = valid_motion_readiness(
                    self._usb_motion_readiness, now=now,
                )
                if not self._usb_guard.allow_velocity(
                    command, status, now=now, navigation_ready=motion_ready,
                ):
                    self._link.set_command(0.0, 0.0, 0.0)
                    if any(value != 0.0 for value in command):
                        transitioned = self._usb_guard.request_stop(now=now)
                        was_authorized = previous_guard_state in (
                            UsbGuardState.ARM_PENDING, UsbGuardState.ARMED,
                            UsbGuardState.ACTIVE,
                        )
                        if ((transitioned or was_authorized)
                                and not self._link.stop_burst_pending):
                            self._link.disarm()
                    return
            self._link.set_command(*command)

    def _on_auto(self, message: Bool) -> None:
        if self._usb_guard is not None:
            now = time.monotonic()
            self._refresh_usb_guard(now)
            if not self._usb_guard.request_auto(message.data, now=now):
                self._link.set_auto(False)
                return
        self._link.set_auto(message.data)

    def _arm(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._usb_guard is not None:
            now = time.monotonic()
            self._refresh_usb_guard(now)
            allowed = self._usb_guard.request_arm(now=now)
            response.success = allowed and self._link.arm()
            if allowed and not response.success:
                self._usb_guard.request_stop(now=now)
        else:
            response.success = self._link.arm()
        response.message = 'Arm requested' if response.success else 'Drive is not ready to arm'
        return response

    def _disarm(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._usb_guard is not None:
            self._usb_guard.request_stop(now=time.monotonic())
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
        if self._usb_guard is not None:
            now = time.monotonic()
            self._refresh_usb_guard(now)
            source = 'ps4' if request.data else 'rviz'
            if not self._usb_guard.request_source(source, now=now):
                response.success = False
                response.message = 'Source change requires a fresh disarmed USB drive link'
                return response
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
        self._dispatch_link_outputs(sample)
        self._refresh_usb_guard(time.monotonic())

    def _tick(self) -> None:
        sample = self._link.tick()
        self._dispatch_link_outputs(sample)
        self._refresh_usb_guard(time.monotonic())

    def _refresh_usb_guard(self, now: float) -> dict:
        status = self._link.status()
        if self._usb_guard is None:
            return status
        transport = self._link.transport
        self._usb_guard.update(
            bool(transport and transport.connected),
            bool(transport and transport.ready),
            status,
            now=now,
        )
        return status

    def _on_navigation_readiness(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
        except (TypeError, ValueError, RecursionError):
            self._usb_motion_readiness = None
            return
        self._usb_motion_readiness = sample if isinstance(sample, dict) else None

    def _dispatch_link_outputs(self, sample: State | None) -> None:
        """Publish each accepted STATE once and drain other USB channels in one place."""
        if sample is not None and self._odometry is not None:
            self._publish_odometry(sample)
        self._dispatch_usb_records()

    def _dispatch_usb_records(self) -> None:
        """Dispatch authenticated SCAN/HARDWARE independently of drive STATE."""
        if self._usb_scan_reassembler is None:
            return
        from vehicle_lidar.usb_wire import (
            Channel,
            SCAN_FRAGMENT_HEADER,
            decode_hardware_payload,
            decode_scan_payload,
        )

        for event in self._link.drain_transport_events():
            record = event.record
            try:
                if record.channel == Channel.SCAN:
                    lidar_boot, scan_seq, start_us, end_us, index, _count = (
                        SCAN_FRAGMENT_HEADER.unpack_from(record.payload)
                    )
                    if index == 0:
                        self._usb_scan_received_ns = event.received_monotonic_ns
                    complete = self._usb_scan_reassembler.add(record)
                    if complete is not None:
                        (lidar_boot, scan_seq, start_us, end_us, serialized) = complete
                        received_ns = self._usb_scan_received_ns
                        self._usb_scan_received_ns = None
                        if received_ns is None:
                            received_ns = event.received_monotonic_ns
                        self._publish_usb_scan(
                            lidar_boot, scan_seq, start_us, end_us, serialized, received_ns,
                        )
                elif record.channel == Channel.HARDWARE:
                    decoded = decode_hardware_payload(record.payload)
                    age_s = (time.monotonic_ns() - event.received_monotonic_ns) / 1e9
                    if not math.isfinite(age_s) or age_s < 0.0 or age_s > 1.5:
                        self._usb_hardware_rejections += 1
                        continue
                    capabilities = getattr(self._usb_transport, 'capabilities', None)
                    if capabilities is None:
                        self._usb_hardware_rejections += 1
                        continue
                    from vehicle_lidar.odometry import usb_hardware_status_message

                    data = usb_hardware_status_message(
                        decoded,
                        age_s,
                        build_id=capabilities.build_id,
                    )
                    if data is None:
                        self._usb_hardware_rejections += 1
                        continue
                    self._usb_hardware_last_received_ns = event.received_monotonic_ns
                    self._usb_hardware.publish(String(data=data))
            except (ValueError, struct.error):
                self._usb_reassembly_rejections += 1

    def _publish_usb_scan(
        self,
        lidar_boot_id: int,
        scan_seq: int,
        start_us: int,
        end_us: int,
        serialized: bytes,
        received_ns: int,
    ) -> None:
        from sensor_msgs.msg import LaserScan
        from vehicle_lidar.protocol import (
            ProtocolError,
            require_fresh_bridge_frame,
            sequence_delta,
            validate_scan,
        )
        from vehicle_lidar.scan_node import laser_scan_fields
        from vehicle_lidar.usb_wire import decode_scan_payload

        try:
            scan = decode_scan_payload(serialized)
            scan.update({
                'boot_id': lidar_boot_id,
                'seq': scan_seq,
                'start_us': start_us,
                'end_us': end_us,
                'bridge_received_monotonic_ns': received_ns,
            })
            validate_scan(scan)
            age_s = require_fresh_bridge_frame(
                scan, time.monotonic_ns(), self._usb_max_scan_age,
            )
            if self._usb_scan_boot_id != lidar_boot_id:
                self._usb_scan_boot_id = lidar_boot_id
                self._usb_scan_seq = None
            if self._usb_scan_seq is not None:
                delta = sequence_delta(scan_seq, self._usb_scan_seq)
                if delta == 0 or delta >= 0x80000000:
                    self._usb_scan_rejections += 1
                    return
                if delta > 1:
                    self._usb_scan_gaps += delta - 1
            now = self.get_clock().now().to_msg()
            fields = laser_scan_fields(
                scan,
                now_sec=now.sec,
                now_nanosec=now.nanosec,
                bridge_age_s=age_s,
                frame_id=self._usb_frame_id,
                mirror_scan=self._usb_mirror_scan,
                mirror_scan_left_right=self._usb_mirror_scan_left_right,
                range_min_m=self._usb_range_min,
                range_max_m=self._usb_range_max,
                latency_compensation_s=self._usb_latency,
            )
        except (ProtocolError, ValueError, KeyError):
            self._usb_scan_rejections += 1
            return
        message = LaserScan()
        message.header.stamp.sec = fields['stamp_sec']
        message.header.stamp.nanosec = fields['stamp_nanosec']
        message.header.frame_id = fields['frame_id']
        message.angle_min = fields['angle_min']
        message.angle_increment = fields['angle_increment']
        message.angle_max = fields['angle_max']
        message.time_increment = fields['time_increment']
        message.scan_time = fields['scan_time']
        message.range_min = fields['range_min']
        message.range_max = fields['range_max']
        message.ranges = fields['ranges']
        message.intensities = fields['intensities']
        self._usb_scan.publish(message)
        self._usb_scan_seq = scan_seq
        self._usb_scan_last_received_ns = received_ns
        self._usb_scan_published += 1

    def _publish_usb_diagnostics(self) -> None:
        if self._usb_diagnostics is None:
            return
        now_ns = time.monotonic_ns()

        def age_seconds(received_ns: int | None) -> float | None:
            if received_ns is None:
                return None
            age = (now_ns - received_ns) / 1e9
            return age if math.isfinite(age) and age >= 0.0 else None

        if self._usb_transport is None:
            diagnostics = {
                'connected': False,
                'ready': False,
                'disconnect_reason': self._usb_error or 'drive secret unavailable',
                'dropped_records': 0,
                'rejected_records': 0,
                'stale_records': 0,
                'outer_sequence_gaps': 0,
                'event_queue_depth': 0,
                'drive_queue_depth': 0,
                'outbound_queue_depth': 0,
                'reconnect_count': 0,
            }
        else:
            diagnostics = self._usb_transport.diagnostics()
        diagnostics.update({
            'scan_age_s': age_seconds(self._usb_scan_last_received_ns),
            'hardware_age_s': age_seconds(self._usb_hardware_last_received_ns),
            'scan_published': self._usb_scan_published,
            'scan_rejections': self._usb_scan_rejections,
            'scan_sequence_gaps': self._usb_scan_gaps,
            'reassembly_rejections': self._usb_reassembly_rejections,
            'hardware_rejections': self._usb_hardware_rejections,
        })
        self._usb_diagnostics.publish(String(data=json.dumps(diagnostics, sort_keys=True)))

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
        self._publish_usb_diagnostics()

    def _publish_odometry(self, sample: State) -> None:
        sample_key = (sample.boot_id, sample.sample_us)
        if sample_key == getattr(self, '_last_odom_key', None):
            return
        message = Odometry()
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        latency_ns = Duration(seconds=self._link.state_latency_s()).nanoseconds
        capture_age = self._link.state_capture_age_s()
        if capture_age is None:
            return
        if capture_age > ODOMETRY_MAX_AGE_SECONDS:
            return
        self._last_odom_key = sample_key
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
