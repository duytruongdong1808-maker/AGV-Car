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

"""Arbitrate real-robot Nav2 goals and expose the return-home ROS interfaces."""

from dataclasses import dataclass
import json
import math
import time
from typing import Any

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .navigation_readiness import (
    DRIVE_STATE_FIELDS,
    fresh_message_stamp,
    NAV2_LIFECYCLE_NODES,
    navigation_readiness_missing,
    usable_drive_status,
    usable_map,
    usable_odometry,
    usable_scan,
)
from .return_home import ReturnHomePolicy

# Match the firmware remote envelope (hardware_map.h kRemoteMax*): below about
# 0.10 m/s the open-loop wheel duty cannot overcome motor stiction.
MAX_LINEAR_MPS = 0.35
MAX_YAW_RADPS = 1.20


@dataclass
class _Goal:
    """One upstream request, including the interval before Nav2 accepts it."""

    dashboard: Any = None
    result: Future | None = None
    handle: Any = None
    cancel: bool = False
    managed_return_home: bool = False


class ReturnHomeNode(Node):
    """Allow at most one authorized goal on the real robot's Nav2 lane."""

    def __init__(self) -> None:
        """Set up return policy, velocity gate, and optional Nav2 action proxy."""
        super().__init__('return_home')
        nav2 = self.declare_parameter('nav2', False).value
        self._localization_mode = self.declare_parameter('localization_mode', 'slam').value
        if self._localization_mode not in {'slam', 'amcl'}:
            raise ValueError('localization_mode must be slam or amcl')
        self._policy = ReturnHomePolicy()
        self._allow_return_home = self.declare_parameter(
            'allow_return_home', True,
        ).value
        self._drive: dict = {}
        self._drive_at = -math.inf
        self._hardware_status: dict | None = None
        self._hardware_at = -math.inf
        self._hardware_age_s = math.inf
        self._scan_valid = False
        self._scan_at = -math.inf
        self._scan_age_s = math.inf
        self._odometry_valid = False
        self._odometry_at = -math.inf
        self._odometry_age_s = math.inf
        self._map_valid = False
        self._localization_guard: dict | None = None
        self._localization_guard_at: float | None = None
        self._lifecycle_clients: dict[str, Any] = {}
        self._lifecycle_pending: dict[str, Any] = {}
        self._lifecycle_pending_at: dict[str, float] = {}
        self._lifecycle_states: dict[str, tuple[bool, float]] = {}
        self._present_until = -math.inf
        self._goal: _Goal | None = None
        self._managed_home: dict[str, float] | None = None
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._state = self.create_publisher(String, '/robot/return_home_state', 1)
        self._speed = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self._disarm = self.create_client(Trigger, '/robot/drive/disarm')
        self._downstream = None
        self._upstream = None
        if nav2:
            self._downstream = ActionClient(self, NavigateToPose, '/robot/nav2/navigate_to_pose')
            self._upstream = ActionServer(
                self, NavigateToPose, '/navigate_to_pose',
                goal_callback=self._admit_goal, handle_accepted_callback=self._accept_goal,
                cancel_callback=self._cancel_goal,
            )
            self._velocity = self.create_publisher(Twist, '/robot/nav2/cmd_vel_limited', 1)
            self.create_subscription(Twist, '/cmd_vel_smoothed', self._on_velocity, 1)
            names = set(NAV2_LIFECYCLE_NODES)
            if self._localization_mode == 'slam':
                names.add('slam_toolbox')
            else:
                names.update({'map_server', 'amcl'})
            self._lifecycle_clients = {
                name: self.create_client(GetState, f'/{name}/get_state')
                for name in sorted(names)
            }
            map_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(LaserScan, '/scan', self._on_scan,
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self._on_odometry,
                                     qos_profile_sensor_data)
            self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
            self.create_subscription(String, '/robot/hardware_status', self._on_hardware_status, 1)
            if self._localization_mode == 'amcl':
                self.create_subscription(
                    String, '/localization_guard/state', self._on_localization_guard,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            self.create_timer(0.5, self._poll_lifecycle)
        self.create_subscription(String, '/robot/drive_state', self._on_drive, 1)
        self.create_subscription(Bool, '/robot/operator_present', self._on_operator, 1)
        self.create_service(Trigger, '/robot/return_home/start', self._start)
        self.create_service(
            Trigger, '/robot/return_home/prepare_managed', self._start_managed,
        )
        self.create_service(Trigger, '/robot/return_home/cancel', self._cancel)
        self.create_service(Trigger, '/robot/return_home/set_home', self._set_home)
        self.create_service(Trigger, '/robot/navigation/stop', self._stop)
        self.create_timer(0.1, self._evaluate)
        self.create_timer(0.5, self._publish)

    def _pose(self) -> dict[str, float] | None:
        try:
            sample = self._tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return None
        stamp = Time.from_msg(sample.header.stamp)
        age_ns = self.get_clock().now().nanoseconds - stamp.nanoseconds
        if age_ns < -100_000_000 or age_ns > 1_000_000_000:
            return None
        p, q = sample.transform.translation, sample.transform.rotation
        if not all(math.isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return None
        if q.x**2 + q.y**2 + q.z**2 + q.w**2 <= 1e-12:
            return None
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return {'x': p.x, 'y': p.y, 'yaw': yaw}

    def _on_scan(self, message: LaserScan) -> None:
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        stamp_ros = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self._scan_valid = (
            message.header.frame_id == 'lidar_link'
            and math.isfinite(message.scan_time) and message.scan_time > 0.0
            and math.isfinite(message.time_increment) and message.time_increment >= 0.0
            and fresh_message_stamp(stamp_ros, now_ros, 1.5)
            and usable_scan(
                message.ranges, message.angle_min, message.angle_max,
                message.angle_increment, message.range_min, message.range_max,
            )
        )
        self._scan_at = time.monotonic() if self._scan_valid else -math.inf
        self._scan_age_s = max(0.0, now_ros - stamp_ros) if self._scan_valid else math.inf

    def _on_odometry(self, message: Odometry) -> None:
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        stamp_ros = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self._odometry_valid = (
            usable_odometry(message)
            and fresh_message_stamp(stamp_ros, now_ros, 0.45)
        )
        self._odometry_at = time.monotonic() if self._odometry_valid else -math.inf
        self._odometry_age_s = max(0.0, now_ros - stamp_ros) if self._odometry_valid else math.inf

    def _on_map(self, message: OccupancyGrid) -> None:
        self._map_valid = usable_map(message)

    def _on_hardware_status(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
            age = sample['age_s']
            status = sample['status']
            valid = (
                isinstance(sample, dict)
                and type(sample.get('version')) is int and sample['version'] == 1
                and type(age) in (int, float) and math.isfinite(age) and age >= 0.0
                and isinstance(status, dict)
            )
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            valid = False
        if not valid:
            self._hardware_status = None
            self._hardware_age_s = math.inf
            self._hardware_at = -math.inf
            return
        self._hardware_status = status
        self._hardware_age_s = float(age)
        self._hardware_at = time.monotonic()

    def _on_localization_guard(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
            valid = (
                isinstance(sample, dict)
                and type(sample.get('lost')) is bool
                and all(type(sample.get(name)) in (int, float)
                        and math.isfinite(sample[name]) and sample[name] >= 0.0
                        for name in ('xy_std_m', 'yaw_std_rad'))
            )
        except (TypeError, ValueError, OverflowError, RecursionError):
            valid = False
        self._localization_guard = sample if valid else None
        self._localization_guard_at = time.monotonic() if valid else None

    def _poll_lifecycle(self) -> None:
        now = time.monotonic()
        for name, client in self._lifecycle_clients.items():
            pending = self._lifecycle_pending.get(name)
            if pending is not None and not pending.done():
                if now - self._lifecycle_pending_at.get(name, now) <= 1.5:
                    continue
                self._lifecycle_pending.pop(name, None)
                self._lifecycle_pending_at.pop(name, None)
                pending.cancel()
                self._lifecycle_states[name] = (False, now)
            elif pending is not None:
                self._lifecycle_pending.pop(name, None)
                self._lifecycle_pending_at.pop(name, None)
            if not client.service_is_ready():
                continue
            try:
                future = client.call_async(GetState.Request())
            except Exception as exc:
                self.get_logger().warning(f'Cannot query /{name}/get_state: {exc}')
                self._lifecycle_states[name] = (False, time.monotonic())
                continue
            self._lifecycle_pending[name] = future
            self._lifecycle_pending_at[name] = now
            future.add_done_callback(
                lambda result, node=name: self._on_lifecycle_state(node, result)
            )

    def _on_lifecycle_state(self, name: str, future: Any) -> None:
        if self._lifecycle_pending.get(name) is not future:
            return
        try:
            active = future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
        except Exception:
            active = False
        self._lifecycle_states[name] = (active, time.monotonic())
        self._lifecycle_pending.pop(name, None)
        self._lifecycle_pending_at.pop(name, None)

    def _lifecycle_active(self, names: set[str]) -> bool:
        now = time.monotonic()
        return all(
            name in self._lifecycle_states
            and self._lifecycle_states[name][0]
            and 0.0 <= now - self._lifecycle_states[name][1] <= 1.5
            for name in names
        )

    def _navigation_missing(self, require_auto_locked: bool) -> tuple[str, ...]:
        """Fail closed unless the live robot, localizer, TF, and Nav2 are ready."""
        now = time.monotonic()
        localizer_names = (
            {'slam_toolbox'} if self._localization_mode == 'slam'
            else {'map_server', 'amcl'}
        )
        tf_ready = self._pose() is not None and all(
            self._tf.can_transform(target, source, Time())
            for target, source in (
                ('map', 'odom'), ('odom', 'base_footprint'),
                ('base_footprint', 'lidar_link'),
            )
        )
        return navigation_readiness_missing(
            now=now,
            drive=self._drive,
            drive_at=self._drive_at,
            hardware_status=self._hardware_status,
            hardware_at=self._hardware_at,
            hardware_age_s=self._hardware_age_s,
            scan_valid=self._scan_valid,
            scan_at=self._scan_at,
            scan_age_s=self._scan_age_s,
            odometry_valid=self._odometry_valid,
            odometry_at=self._odometry_at,
            odometry_age_s=self._odometry_age_s,
            map_valid=self._map_valid,
            localization_mode=self._localization_mode,
            localizer_active=self._lifecycle_active(localizer_names),
            localization_guard=self._localization_guard,
            localization_guard_at=self._localization_guard_at,
            transforms_ready=tf_ready,
            nav2_active=self._lifecycle_active(set(NAV2_LIFECYCLE_NODES)),
            action_ready=(self._downstream is not None
                          and self._downstream.server_is_ready()),
            require_auto_locked=require_auto_locked,
        )

    def _on_drive(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
            if not usable_drive_status(sample):
                raise ValueError('invalid drive status')
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            self._drive = {}
            self._drive_at = -math.inf
            self._evaluate()
            return
        if sample.keys() != DRIVE_STATE_FIELDS:
            self._drive = {}
            self._drive_at = -math.inf
            self._evaluate()
            return
        self._drive = sample
        self._drive_at = time.monotonic()
        self._evaluate()

    def _on_operator(self, message: Bool) -> None:
        self._present_until = time.monotonic() + 1.0 if message.data else -math.inf
        self._evaluate()

    def _evaluate(self) -> None:
        now = time.monotonic()
        armed = now - self._drive_at <= 1.0 and self._drive.get('armed', False)
        if not getattr(self, '_allow_return_home', True) and now >= self._present_until:
            self._stop_goal()
            return
        was_returning = self._policy.returning
        record_home = armed and not self._policy.armed and self._policy.home is None
        reason = self._policy.update(
            now, armed=armed, present=now < self._present_until,
            loss=self._drive.get('loss', 0.0), rtt_ms_p95=self._drive.get('rtt_ms_p95'),
            stop_reason=self._drive.get('stop_reason', ''),
            pose=self._pose() if record_home else None,
        )
        if record_home and self._policy.armed and self._policy.home is None:
            self.get_logger().warning(
                'Armed without a fresh map pose; home is unset until the next arm or Set home'
            )
        if not self._policy.armed:
            self._stop_goal()
            self._managed_home = None
            if was_returning:
                self._publish()
        goal = getattr(self, '_goal', None)
        if goal is not None and not goal.cancel and getattr(self, '_downstream', None) is not None:
            require_auto_locked = goal.dashboard is not None and not self._policy.returning
            missing = self._navigation_missing(require_auto_locked)
            if missing:
                self.get_logger().warning(
                    'Navigation readiness lost; stopping active goal: ' + ', '.join(missing),
                    throttle_duration_sec=2.0,
                )
                if getattr(goal, 'managed_return_home', False):
                    self._policy.finish('failed')
                    self._managed_home = None
                    self._publish()
                self._stop_goal()
        if reason is not None:
            if not getattr(self, '_allow_return_home', True):
                self._stop_goal()
                if self._disarm.service_is_ready():
                    self._disarm.call_async(Trigger.Request())
                return
            error = self._begin_return(reason)
            if error is not None:
                self.get_logger().warning(f'Return home {reason} stopped: {error}')
                self._policy.finish(reason)
                self._stop_goal()
                if self._disarm.service_is_ready():
                    self._disarm.call_async(Trigger.Request())
                self._publish()

    def _publish(self) -> None:
        self._state.publish(String(data=json.dumps(self._policy.state())))
        message = SpeedLimit(percentage=True, speed_limit=self._policy.speed_limit)
        message.header.stamp = self.get_clock().now().to_msg()
        self._speed.publish(message)

    def _begin_return(self, reason: str, *, managed: bool = False) -> str | None:
        if not getattr(self, '_allow_return_home', True):
            return 'Return Home is disabled for this profile'
        if self._downstream is None or not self._downstream.server_is_ready():
            return 'Nav2 navigate_to_pose action is unavailable'
        if managed and (self._goal is not None or self._policy.returning):
            return 'another navigation or Return Home goal is active'
        missing = self._navigation_missing(require_auto_locked=False)
        if missing:
            return 'Navigation readiness failed: ' + ', '.join(missing)
        error = self._policy.start(reason)
        if error is None:
            if managed:
                self._managed_home = self._policy.take_goal()
                if self._managed_home is None:
                    self._policy.finish('failed')
                    return 'Home pose is unavailable'
            else:
                self._managed_home = None
            self._publish()
            self._stop_goal()
            if not managed:
                self._send_home_if_idle()
        return error

    def _start(self, _, response):
        error = self._begin_return('manual')
        response.success = error is None
        response.message = error or 'Return home requested'
        return response

    def _start_managed(self, _, response):
        error = self._begin_return('managed', managed=True)
        response.success = error is None
        response.message = error or 'Managed Return Home is ready'
        return response

    def _cancel(self, request, response):
        if self._policy.returning:
            return self._stop(request, response)
        response.success = True
        response.message = 'No return in progress'
        return response

    def _stop(self, _, response):
        self._policy.finish('cancel')
        self._managed_home = None
        self._stop_goal()
        self._publish()
        response.success = True
        response.message = 'Navigation stopped'
        return response

    def _set_home(self, _, response):
        pose = self._pose()
        response.success = pose is not None
        if pose is not None:
            self._policy.set_home(pose)
            self._publish()
        response.message = 'Home set' if response.success else 'No fresh map pose is available'
        return response

    def _admit_goal(self, request) -> GoalResponse:
        if (not getattr(self, '_allow_return_home', True)
                and time.monotonic() >= self._present_until):
            return GoalResponse.REJECT
        managed_home = getattr(self, '_managed_home', None)
        managed = managed_home is not None and self._policy.returning
        missing = self._navigation_missing(require_auto_locked=not self._policy.returning)
        if (
            self._policy.armed and self._goal is None and not missing
            and (not self._policy.returning or (managed and self._managed_goal_matches(request)))
        ):
            return GoalResponse.ACCEPT
        if missing:
            self.get_logger().warning(
                'Rejected navigation goal; readiness missing: ' + ', '.join(missing),
                throttle_duration_sec=2.0,
            )
        return GoalResponse.REJECT

    def _managed_goal_matches(self, request) -> bool:
        target = self._managed_home
        pose = getattr(getattr(request, 'pose', None), 'pose', None)
        position = getattr(pose, 'position', None)
        orientation = getattr(pose, 'orientation', None)
        frame = getattr(getattr(request, 'pose', None), 'header', None)
        if target is None or getattr(frame, 'frame_id', '') != 'map':
            return False
        values = (
            getattr(position, 'x', math.nan), getattr(position, 'y', math.nan),
            getattr(orientation, 'x', math.nan), getattr(orientation, 'y', math.nan),
            getattr(orientation, 'z', math.nan), getattr(orientation, 'w', math.nan),
        )
        if not all(math.isfinite(value) for value in values):
            return False
        x, y, qx, qy, qz, qw = values
        norm = qx * qx + qy * qy + qz * qz + qw * qw
        if (
            norm <= 1e-12 or abs(norm - 1.0) > 1e-3
            or abs(qx) > 1e-3 or abs(qy) > 1e-3
        ):
            return False
        yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
        yaw_error = math.atan2(
            math.sin(yaw - target['yaw']), math.cos(yaw - target['yaw']),
        )
        return (
            abs(x - target['x']) <= 1e-4
            and abs(y - target['y']) <= 1e-4
            and abs(yaw_error) <= 1e-4
        )

    def _accept_goal(self, handle) -> None:
        goal = _Goal(
            dashboard=handle, result=Future(),
            managed_return_home=self._managed_home is not None,
        )

        async def execute(_):
            return await goal.result

        handle.execute(execute)
        self._send(goal, handle.request)

    def _cancel_goal(self, handle) -> CancelResponse:
        if self._goal is None or self._goal.dashboard != handle:
            return CancelResponse.REJECT
        self._stop_goal()
        return CancelResponse.ACCEPT

    def _send_home_if_idle(self) -> None:
        if (
            self._goal is not None or not self._policy.returning
            or getattr(self, '_managed_home', None) is not None
        ):
            return
        missing = self._navigation_missing(require_auto_locked=False)
        if missing:
            self._fail_return('Navigation readiness failed: ' + ', '.join(missing))
            return
        target = self._policy.take_goal()
        if target is None:
            return
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'map'
        request.pose.header.stamp = self.get_clock().now().to_msg()
        request.pose.pose.position.x = float(target['x'])
        request.pose.pose.position.y = float(target['y'])
        request.pose.pose.orientation.z = math.sin(target['yaw'] / 2)
        request.pose.pose.orientation.w = math.cos(target['yaw'] / 2)
        self._send(_Goal(), request)

    def _send(self, goal: _Goal, request) -> None:
        self._goal = goal
        if self._downstream is None:
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result())
            return
        missing = self._navigation_missing(
            require_auto_locked=goal.dashboard is not None and not self._policy.returning
        )
        if missing:
            self.get_logger().warning('Navigation readiness lost before goal send: '
                                      + ', '.join(missing))
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result())
            return

        def feedback(message):
            if goal.dashboard is not None and not goal.cancel and goal.dashboard.is_active:
                goal.dashboard.publish_feedback(message.feedback)

        try:
            pending = self._downstream.send_goal_async(request, feedback_callback=feedback)
        except Exception as exc:
            self.get_logger().error(f'Cannot request Nav2 goal: {exc}')
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result())
            return
        pending.add_done_callback(lambda future: self._on_accepted(goal, future))

    def _on_accepted(self, goal: _Goal, future) -> None:
        try:
            handle = future.result()
            if handle.accepted:
                goal.handle = handle
                if goal.cancel:
                    self._cancel_upstream(goal)
                handle.get_result_async().add_done_callback(lambda f: self._on_result(goal, f))
                return
        except Exception as exc:
            self.get_logger().error(f'Cannot get Nav2 goal response: {exc}')
        self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result())

    def _on_result(self, goal: _Goal, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'Cannot get Nav2 result: {exc}')
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result())
        else:
            self._finish_goal(goal, result.status, result.result)

    def _finish_goal(self, goal: _Goal, status: int, result) -> None:
        self._goal = None
        self._velocity.publish(Twist())
        if goal.dashboard is not None:
            if goal.dashboard.is_cancel_requested:
                goal.dashboard.canceled()
            elif status == GoalStatus.STATUS_SUCCEEDED and not goal.cancel:
                goal.dashboard.succeed()
            else:
                goal.dashboard.abort()
            goal.result.set_result(result)
            if getattr(goal, 'managed_return_home', False) and not goal.cancel:
                reason = 'succeeded' if status == GoalStatus.STATUS_SUCCEEDED else 'failed'
                self._policy.finish(reason)
                self._managed_home = None
                self._publish()
        elif self._policy.returning:
            reason = 'succeeded' if status == GoalStatus.STATUS_SUCCEEDED else 'failed'
            self._policy.finish(reason)
            self._publish()
        self._send_home_if_idle()

    def _fail_return(self, reason: str) -> None:
        self.get_logger().warning(f'Return home stopped: {reason}')
        self._policy.finish('failed')
        self._managed_home = None
        self._stop_goal()
        if self._disarm.service_is_ready():
            self._disarm.call_async(Trigger.Request())
        self._publish()

    def _stop_goal(self) -> None:
        goal = self._goal
        if goal is not None and not goal.cancel:
            goal.cancel = True
            self._velocity.publish(Twist())
            if goal.handle is not None:
                self._cancel_upstream(goal)

    def _cancel_upstream(self, goal: _Goal) -> None:
        try:
            goal.handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().error(f'Cannot cancel Nav2 goal: {exc}')

    def _on_velocity(self, velocity: Twist) -> None:
        goal = self._goal
        if (not getattr(self, '_allow_return_home', True)
                and time.monotonic() >= self._present_until):
            self._stop_goal()
            self._velocity.publish(Twist())
            return
        if (not self._policy.armed or goal is None or goal.cancel or goal.handle is None):
            self._velocity.publish(Twist())
            return
        require_auto_locked = goal.dashboard is not None and not self._policy.returning
        missing = self._navigation_missing(require_auto_locked)
        if missing:
            self._stop_goal()
            self._velocity.publish(Twist())
            return
        # The smoother bounds each axis. Bound the vector and recovery motions
        # before Collision Monitor predicts the path and publishes to the mux.
        ratio = self._policy.speed_limit / 100.0
        x, y, yaw = velocity.linear.x, velocity.linear.y, velocity.angular.z
        if all(math.isfinite(value) for value in (x, y, yaw)):
            length = math.hypot(x, y)
            limit = MAX_LINEAR_MPS * ratio
            if length > limit:
                x, y = x * (limit / length), y * (limit / length)
            output = Twist()
            output.linear.x, output.linear.y = x, y
            yaw_limit = MAX_YAW_RADPS * ratio
            output.angular.z = max(-yaw_limit, min(yaw_limit, yaw))
            self._velocity.publish(output)
        else:
            self._velocity.publish(Twist())

    def destroy_node(self) -> bool:
        """Destroy the action endpoints with their owning node."""
        if self._upstream is not None:
            self._upstream.destroy()
            self._downstream.destroy()
        return super().destroy_node()


def run(args: list[str] | None = None) -> None:
    """Run the supervisor on a single executor thread."""
    rclpy.init(args=args)
    node = None
    try:
        node = ReturnHomeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
