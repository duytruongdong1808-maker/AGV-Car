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

"""Supervise RViz navigation without generating goals."""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import time
from typing import Any

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, UInt64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from vehicle_operator_interfaces.msg import CollisionSample, GoalEpoch, GuardedVelocity
from vehicle_operator_interfaces.srv import ConfirmDisarm

from .collision_authority import CollisionAuthority, GoalFence
from .navigation_readiness import (
    DRIVE_MAX_AGE_SECONDS,
    DRIVE_STATE_FIELDS,
    NAV2_LIFECYCLE_MAX_AGE_SECONDS,
    fresh_message_stamp,
    SINGLE_GOAL_NODES,
    navigation_readiness_missing,
    valid_linked_drive_sample,
    usable_map,
    usable_odometry,
    usable_scan,
)

# Match the firmware remote envelope (hardware_map.h kRemoteMax*): below about
# 0.10 m/s the open-loop wheel duty cannot overcome motor stiction.
MAX_LINEAR_MPS = 0.35
MAX_YAW_RADPS = 1.20
DISARM_RETRY_S = 0.5
DISARM_REPLY_TIMEOUT_S = 1.0
CONTROLLER_OUTPUT_TIMEOUT_S = 1.0
SHUTDOWN_SETTLE_TIMEOUT_S = 10.0
LOCALIZER_LIFECYCLE_MAX_AGE_SECONDS = 1.5


def _lifecycle_max_age(name: str) -> float:
    return (NAV2_LIFECYCLE_MAX_AGE_SECONDS if name in SINGLE_GOAL_NODES
            else LOCALIZER_LIFECYCLE_MAX_AGE_SECONDS)


@dataclass
class _Goal:
    """One upstream request, including the interval before Nav2 accepts it."""

    dashboard: Any = None
    result: Future | None = None
    handle: Any = None
    cancel: bool = False
    authority: tuple[str, int] | None = None
    controller_start_timestamp_ns: int = 0
    controller_writer: Any = None
    controller_last_source_ns: int = 0
    controller_output_started: bool = False
    controller_output_at: float = -math.inf
    smoother_output_at: float = -math.inf
    smoother_last_source_ns: int = 0
    smoother_barrier_next_at: float = -math.inf
    goal_id: str = ''
    goal_generation: int = 0
    goal_epoch_active: bool = False
    smoother_zero_barrier_seen: bool = False

    def output_timeout(self, now: float) -> str | None:
        if self.controller_output_started and now - self.controller_output_at > CONTROLLER_OUTPUT_TIMEOUT_S:
            return 'controller_output_timeout'
        if self.smoother_output_at != -math.inf and now - self.smoother_output_at > CONTROLLER_OUTPUT_TIMEOUT_S:
            return 'smoother_output_timeout'
        return None


class NavSupervisor(Node):
    """Accept at most one operator goal on the real Nav2 lane."""

    def __init__(self) -> None:
        """Set up an optional Nav2 proxy and its motion checks."""
        super().__init__('nav_supervisor')
        nav2 = self.declare_parameter('nav2', False).value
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
        self._lifecycle_clients: dict[str, Any] = {}
        self._lifecycle_pending: dict[str, Any] = {}
        self._lifecycle_pending_at: dict[str, float] = {}
        self._lifecycle_states: dict[str, tuple[bool, float]] = {}
        self._lifecycle_sampled_at: dict[str, float] = {}
        self._present_until = -math.inf
        self._goal: _Goal | None = None
        self._goal_epoch_id = ''
        self._goal_epoch_generation = 0
        self._goal_epoch_active = False
        self._goal_epoch_pub = None
        # The smoother has no goal identifier on its Twist output.  After a
        # dispatched goal, wait for its ordered stream to drain before reuse.
        # A leftover GoalFence also blocks restart after an unresolved goal.
        self._handoff_pending = False
        self._handoff_writer = None
        self._handoff_barrier_ns = 0
        self._terminal_fence_pending = False
        self._degraded_since: float | None = None
        self._link_fault = False
        self._fault_id = 0
        self._confirmed_until_ns = 0
        self._collision = CollisionAuthority()
        ros_home = Path(os.environ.get('ROS_HOME', '~/.ros')).expanduser()
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        self._fence = GoalFence(ros_home / f'nav_supervisor-{domain}.unresolved')
        self._shutdown_deadline: float | None = None
        self._shutdown_disarm_sample_ns = 0
        if nav2 and self._fence.path.exists():
            self._warn('recovery_required: persistent goal fence from a previous session')
        self._disarm_pending = None
        self._disarm_sent_at = -math.inf
        self._disarm_next_at = -math.inf
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._disarm = self.create_client(ConfirmDisarm, '/robot/drive/confirm_disarm')
        self._downstream = None
        self._upstream = None
        if nav2:
            self._downstream = ActionClient(self, NavigateToPose, '/robot/nav2/navigate_to_pose')
            self._upstream = ActionServer(
                self, NavigateToPose, '/navigate_to_pose',
                goal_callback=self._admit_goal, handle_accepted_callback=self._accept_goal,
                cancel_callback=self._cancel_goal,
            )
            self._velocity = self.create_publisher(GuardedVelocity, '/robot/nav2/cmd_vel_limited', 1)
            self._smoother_verified = self.create_publisher(
                GuardedVelocity, '/robot/nav2/controller_verified', 1,
            )
            self._goal_epoch_pub = self.create_publisher(
                GoalEpoch, '/robot/nav2/goal_epoch',
                QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
            self._publish_goal_epoch()
            from vehicle_robot_link.velocity_source_reader import VelocitySourceReader
            self._velocity_source_reader = VelocitySourceReader(self.context.get_domain_id())
            self.create_timer(0.01, self._read_verified_velocity)
            self.create_subscription(
                CollisionSample, '/robot/navigation/collision_sample', self._on_sample, 1,
            )
            self._lifecycle_clients = {
                name: self.create_client(GetState, f'/{name}/get_state')
                for name in sorted(set(SINGLE_GOAL_NODES) | {'slam_toolbox'})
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
            self._lifecycle_readiness_pub = self.create_publisher(
                String, '/robot/navigation/lifecycle_readiness', 1,
            )
            self.create_timer(0.5, self._lifecycle_tick)
            # Keep the bridge's motion authority proof short-lived without
            # increasing the lifecycle service polling rate.
            self.create_timer(0.1, self._publish_lifecycle_readiness)
        self.create_subscription(String, '/robot/drive_state', self._on_drive, 1)
        self.create_subscription(Bool, '/robot/operator_present', self._on_operator, 1)
        self.create_service(Trigger, '/robot/navigation/stop', self._stop)
        if nav2:
            self.create_subscription(
                UInt64, '/robot/drive/disarm_sample_ns', self._on_shutdown_disarm, 1,
            )
            self.create_service(
                Trigger, '/robot/navigation/prepare_shutdown', self._prepare_shutdown,
            )
        self.create_timer(0.1, self._evaluate)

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

    def _lifecycle_tick(self) -> None:
        self._poll_lifecycle()
        self._publish_lifecycle_readiness()

    def _publish_lifecycle_readiness(self) -> None:
        # Same-host consumers apply their own freshness budget to actual GetState
        # samples. Republishing a snapshot must not make its samples newer.
        self._publish_goal_epoch()
        action_ready = self._downstream.server_is_ready()
        nodes = {
            name: {
                'active': action_ready and self._lifecycle_states.get(name, (False,))[0],
                'sampled_at_monotonic': self._lifecycle_sampled_at.get(name),
            }
            for name in SINGLE_GOAL_NODES
        }
        checked_at = time.monotonic()
        blocker = self._admission_blocker() or ', '.join(
            self._navigation_missing(require_auto_locked=False, pre_start=True)
        )
        execution_ready = not blocker and not self._navigation_missing(require_auto_locked=True)
        # Covers ARM, Auto and the wait for backend acceptance before motion_ready.
        preparation_ready = (
            not self._link_fault and not self._collision_state()[0]
            and checked_at < self._present_until
            and getattr(self, '_shutdown_deadline', None) is None
            and not self._navigation_missing(require_auto_locked=False, pre_start=True)
        )
        self._lifecycle_readiness_pub.publish(
            String(data=json.dumps({
                'version': 1, 'nodes': nodes, 'checked_at': checked_at,
                'start_blocker': blocker, 'execution_ready': execution_ready,
                'motion_ready': self._motion_ready(now=checked_at),
                'preparation_ready': preparation_ready,
            })),
        )

    def _publish_goal_epoch(self) -> None:
        publisher = getattr(self, '_goal_epoch_pub', None)
        if publisher is None:
            return
        publisher.publish(GoalEpoch(
            goal_id=self._goal_epoch_id,
            generation=self._goal_epoch_generation,
            active=self._goal_epoch_active,
        ))

    def _set_goal_epoch(self, goal_id: str, active: bool) -> bool:
        if (not isinstance(goal_id, str) or type(active) is not bool
                or (active and not goal_id)):
            return False
        if goal_id != self._goal_epoch_id or active != self._goal_epoch_active:
            if self._goal_epoch_generation >= 0xFFFFFFFFFFFFFFFF:
                self._goal_epoch_active = False
                self._link_fault = True
                self._warn('goal_epoch_exhausted: drive authority remains revoked')
                self._publish_goal_epoch()
                return False
            self._goal_epoch_generation += 1
            self._goal_epoch_id = goal_id
            self._goal_epoch_active = active
        self._publish_goal_epoch()
        return True

    def _activate_goal_epoch(self, goal: _Goal) -> bool:
        goal.goal_id = self._goal_uuid(goal) or ''
        if not goal.goal_id or not self._set_goal_epoch(goal.goal_id, True):
            return False
        goal.goal_generation = self._goal_epoch_generation
        goal.goal_epoch_active = True
        return True

    def _revoke_goal_epoch(self, goal: _Goal) -> None:
        if not goal.goal_epoch_active:
            return
        goal.goal_epoch_active = False
        self._set_goal_epoch(goal.goal_id, False)

    def _motion_ready(self, *, now: float | None = None) -> bool:
        """Prove an accepted, live goal still owns every navigation interlock."""
        now = time.monotonic() if now is None else now
        goal = getattr(self, '_goal', None)
        if (goal is None or goal.cancel or goal.handle is None or self._link_fault
                or now >= self._present_until or goal.output_timeout(now)):
            return False
        authority = self._current_authority()
        if authority is None or goal.authority != authority:
            return False
        return not self._navigation_missing(require_auto_locked=True)

    def _poll_lifecycle(self) -> None:
        # BT Navigator activates last. Leave lifecycle transitions to Nav2
        # during bringup, then monitor the whole single-goal stack.
        if not self._downstream.server_is_ready():
            return
        now = time.monotonic()
        navigator_active = self._lifecycle_active({'bt_navigator'})
        for name, client in self._lifecycle_clients.items():
            if not navigator_active and name != 'bt_navigator':
                continue
            pending = self._lifecycle_pending.get(name)
            if pending is not None and not pending.done():
                if now - self._lifecycle_pending_at.get(name, now) <= _lifecycle_max_age(name):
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
        now = time.monotonic()
        self._lifecycle_pending.pop(name)
        requested_at = self._lifecycle_pending_at.pop(name, None)
        active, sampled_at = False, now
        # GetState has no source timestamp. Bound its age by request time,
        # not by the potentially delayed executor callback.
        if requested_at is not None and 0.0 <= now - requested_at <= _lifecycle_max_age(name):
            try:
                active = future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
            except Exception:
                pass
            else:
                sampled_at = requested_at
                self._lifecycle_sampled_at[name] = sampled_at
        self._lifecycle_states[name] = (active, sampled_at)
        if not self._lifecycle_pending and getattr(self, '_lifecycle_readiness_pub', None):
            self._publish_lifecycle_readiness()

    def _lifecycle_active(self, names: set[str]) -> bool:
        now = time.monotonic()
        return all(
            name in self._lifecycle_states
            and self._lifecycle_states[name][0]
            and 0.0 <= now - self._lifecycle_states[name][1] <= _lifecycle_max_age(name)
            for name in names
        )

    def _navigation_missing(
        self, require_auto_locked: bool, *, pre_start: bool = False,
    ) -> tuple[str, ...]:
        """Fail closed unless the live robot, localizer, TF, and Nav2 are ready."""
        now = time.monotonic()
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
            localizer_active=self._lifecycle_active({'slam_toolbox'}),
            transforms_ready=tf_ready,
            nav2_active=self._lifecycle_active(set(SINGLE_GOAL_NODES)),
            action_ready=(self._downstream is not None
                          and self._downstream.server_is_ready()),
            require_auto_locked=require_auto_locked, pre_start=pre_start,
        )

    def _on_drive(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
            if not valid_linked_drive_sample(sample):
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

    def _current_authority(self):
        return self._collision.current(time.monotonic_ns())

    @property
    def _collision_blocked(self):
        current = self._current_authority()
        return current is None or (self._goal is not None and self._goal.authority != current)

    def _collision_state(self) -> tuple[bool, str | None, str | None]:
        current = self._current_authority()
        now_ns = time.monotonic_ns()
        if current is None:
            sample = self._collision.sample
            if sample is None:
                return True, 'collision_sample_missing', None
            detail = f'instance={sample.instance!r} stop_epoch={sample.stop_epoch}'
            age_ns = now_ns - sample.steady_ns
            if age_ns < 0 or age_ns > 250_000_000:
                return True, 'collision_sample_stale', f'{detail} age_ms={age_ns / 1e6:.1f}'
            if not sample.clear:
                return True, 'collision_sample_blocked', detail
            return True, 'collision_authority_invalid', detail
        if self._goal is not None and self._goal.authority != current:
            return True, 'collision_authority_changed', f'authority={current!r}'
        return False, None, None

    def _drive_state_detail(self) -> str:
        values = ', '.join(
            f'{key}={self._drive.get(key)!r}'
            for key in ('linked', 'armed', 'auto_locked', 'stop_reason')
        )
        if not self._drive:
            return f'drive_status=missing_or_invalid, {values}'
        return values

    def _warn(self, message: str) -> None:
        try:
            self.get_logger().warning(message)
        except Exception:
            pass

    @staticmethod
    def _goal_uuid(goal: _Goal) -> str | None:
        try:
            return bytes(goal.dashboard.goal_id.uuid).hex()
        except Exception:
            return None

    def _log_goal_stop(
        self, goal: _Goal, steady_ns: int, reason: str, detail: str | None,
    ) -> None:
        try:
            fields = ['nav_supervisor_goal_stop', f'steady_ns={steady_ns}']
            goal_uuid = self._goal_uuid(goal)
            if goal_uuid:
                fields.append(f'goal_uuid={goal_uuid}')
            fields.append(f'reason={reason}')
            if detail:
                fields.append(f'detail={detail!r}')
            self.get_logger().warning(' '.join(fields))
        except Exception:
            pass

    def _log_goal_result(
        self,
        goal: _Goal,
        status: int,
        result: Any,
        steady_ns: int,
        reason: str | None = None,
        detail: str | None = None,
    ) -> None:
        try:
            fields = [
                'nav_supervisor_goal_result',
                f'steady_ns={steady_ns}',
                f'status={status}',
            ]
            goal_uuid = self._goal_uuid(goal)
            if goal_uuid:
                fields.append(f'goal_uuid={goal_uuid}')
            error_code = getattr(result, 'error_code', None)
            if error_code is not None:
                fields.append(f'error_code={error_code}')
            if reason:
                fields.append(f'reason={reason}')
            if detail:
                fields.append(f'detail={detail!r}')
            self.get_logger().warning(' '.join(fields))
        except Exception:
            pass

    def _on_sample(self, message: CollisionSample) -> None:
        publishers = self.count_publishers('/robot/navigation/collision_sample')
        if publishers != 1:
            self._collision.sample = None
            self._stop_goal(
                'collision_sample_publisher_invalid',
                f'publisher_count={publishers}',
            )
            return
        self._collision.observe(message, time.monotonic_ns())
        blocked, reason, detail = self._collision_state()
        if blocked:
            self._stop_goal(reason, detail)

    def _publish_velocity(self, velocity: Twist) -> None:
        msg = GuardedVelocity(
            velocity=velocity,
            goal_id=self._goal_epoch_id,
            goal_generation=self._goal_epoch_generation,
        )
        if self._goal and not self._goal.cancel and not self._collision_blocked:
            msg.sample = self._collision.sample
        self._velocity.publish(msg)

    def _request_goal_smoother_zero(self, goal: _Goal, now: float | None = None) -> None:
        """Repeat a zero at a bounded rate until the active smoother confirms it."""
        if goal.cancel or goal.smoother_zero_barrier_seen:
            return
        now = time.monotonic() if now is None else now
        if now < goal.smoother_barrier_next_at:
            return
        goal.smoother_barrier_next_at = now + 0.1
        self._smoother_verified.publish(GuardedVelocity(
            goal_id=goal.goal_id,
            goal_generation=goal.goal_generation,
            velocity=Twist(),
        ))

    def _on_operator(self, message: Bool) -> None:
        self._present_until = time.monotonic() + 1.0 if message.data else -math.inf
        self._evaluate()

    def _evaluate(self) -> None:
        now = time.monotonic()
        armed = now - self._drive_at <= 1.0 and self._drive.get('armed', False)
        loss = self._drive.get('loss', 0.0)
        rtt = self._drive.get('rtt_ms_p95')
        degraded = armed and (loss > 0.30 or (rtt is not None and rtt > 300))
        if not degraded:
            self._degraded_since = None
        elif self._degraded_since is None:
            self._degraded_since = now
        elif now - self._degraded_since >= 3.0 and not self._link_fault:
            self._fault_id = time.monotonic_ns()
            self._confirmed_until_ns = 0
            self._link_fault = True
        if self._link_fault:
            self._retry_disarm(now)
            if (time.monotonic_ns() < self._confirmed_until_ns
                    and self._drive.get('armed') is False
                    and self._drive.get('linked') is True
                    and self._drive.get('stop_reason') == 'operator_stop'
                    and 0.0 <= self._drive['state_age_s'] + now - self._drive_at <= 1.0):
                self._link_fault = False
                self._degraded_since = None
                if self._disarm_pending is not None:
                    self._disarm_pending.cancel()
                    self._disarm_pending = None
        goal = self._goal
        if goal is None or goal.cancel:
            return
        if reason := goal.output_timeout(now):
            self._stop_goal(reason)
            return
        if not armed:
            if not self._drive:
                reason = 'drive_status_unavailable'
            else:
                reason = 'drive_state_stale' if now - self._drive_at > 1.0 else 'drive_unarmed'
            self._stop_goal(reason, self._drive_state_detail())
        elif now >= self._present_until:
            self._stop_goal('operator_lease_expired')
        elif self._link_fault:
            self._stop_goal('drive_link_fault', self._drive_state_detail())
        else:
            blocked, reason, detail = self._collision_state()
            if blocked:
                self._stop_goal(reason, detail)
            else:
                missing = self._navigation_missing(require_auto_locked=True)
                if missing:
                    self._stop_goal(
                        'navigation_readiness_lost',
                        '; '.join((*missing, self._drive_state_detail())),
                    )

    def _retry_disarm(self, now: float) -> None:
        # A service response is not drive feedback. Keep retrying with at most
        # one request in flight until fresh linked telemetry confirms disarm.
        if self._disarm_pending is not None:
            if not self._disarm_pending.done():
                if now - self._disarm_sent_at < DISARM_REPLY_TIMEOUT_S:
                    return
                self._disarm_pending.cancel()
            else:
                try:
                    ack = self._disarm_pending.result()
                    if ack.fault_id == self._fault_id:
                        self._confirmed_until_ns = ack.valid_until_ns
                except Exception as exc:
                    self._warn(f'Disarm proof unavailable: {exc}')
            self._disarm_pending = None
        if now < self._disarm_next_at or not self._disarm.service_is_ready():
            return
        self._disarm_next_at = now + DISARM_RETRY_S
        self._disarm_sent_at = now
        try:
            self._disarm_pending = self._disarm.call_async(
                ConfirmDisarm.Request(fault_id=self._fault_id))
        except Exception as exc:
            self._warn(f'Cannot request drive disarm: {exc}')

    def _stop(self, _, response):
        self._stop_goal('stop_service')
        response.success = True
        response.message = 'Navigation stopped'
        return response

    def _on_shutdown_disarm(self, message: UInt64) -> None:
        self._shutdown_disarm_sample_ns = message.data

    def _prepare_shutdown(self, _, response):
        """Close goal admission and report when the current run may be stopped."""
        now = time.monotonic()
        if getattr(self, '_shutdown_deadline', None) is None:
            self._shutdown_started_ns = time.monotonic_ns()
            self._shutdown_deadline = now + SHUTDOWN_SETTLE_TIMEOUT_S
            self._stop_goal('prepare_shutdown')

        state_age = self._drive.get('state_age_s')
        sample_ns = getattr(self, '_shutdown_disarm_sample_ns', 0)
        now_ns = time.monotonic_ns()
        disarmed = (
            not self._link_fault
            and self._drive.get('linked') is True
            and self._drive.get('armed') is False
            and self._drive.get('motion_enabled') is False
            and self._drive.get('ps4_active') is False
            and type(state_age) in (int, float)
            and 0.0 <= state_age <= DRIVE_MAX_AGE_SECONDS
            and self._shutdown_started_ns < sample_ns <= now_ns
            and now_ns - sample_ns <= int(DRIVE_MAX_AGE_SECONDS * 1e9)
            and now - self._drive_at + state_age <= DRIVE_MAX_AGE_SECONDS
        )
        fence_exists = self._fence.path.exists()
        if fence_exists and not self._fence.owned:
            response.message = 'recovery_required: previous session fence is unresolved'
            return response

        pending = []
        if self._goal is not None:
            pending.append('Nav2 terminal result')
        elif getattr(self, '_handoff_pending', False) or fence_exists:
            pending.append('verified terminal handoff')
        if not disarmed:
            pending.append('fresh drive disarm')
        if not pending:
            response.success = True
            response.message = 'navigation_settled: stop the launch now'
        else:
            status = 'recovery_required' if now >= self._shutdown_deadline else 'waiting'
            response.message = status + ': ' + ', '.join(pending)
        return response

    def _admission_blocker(self) -> str:
        if getattr(self, '_shutdown_deadline', None) is not None:
            return 'shutdown preparation is active'
        if self._goal is not None:
            return 'another goal is active'
        if self._link_fault:
            return 'drive link fault is active'
        if self._collision_blocked:
            return 'collision authority is missing, blocked, or stale'
        if time.monotonic() >= self._present_until:
            return 'operator lease expired'
        if getattr(self, '_handoff_pending', False):
            return 'smoother handoff is unresolved'
        if self._fence.path.exists():
            return 'persistent goal fence is unresolved'
        return ''

    def _admit_goal(self, request) -> GoalResponse:
        blocker = self._admission_blocker()
        if blocker:
            self._warn('Navigation goal rejected: ' + blocker)
            return GoalResponse.REJECT
        if request.pose.header.frame_id != 'map':
            self._warn('Navigation goal rejected: goal frame is not map')
            return GoalResponse.REJECT
        if request.behavior_tree:
            self._warn('Navigation goal rejected: custom behavior tree is not allowed')
            return GoalResponse.REJECT
        position = request.pose.pose.position
        orientation = request.pose.pose.orientation
        if (
            not all(math.isfinite(value) for value in (
                position.x, position.y, position.z,
                orientation.x, orientation.y, orientation.z, orientation.w,
            ))
            or max(abs(position.z), abs(orientation.x), abs(orientation.y)) > 1e-6
            or not math.isclose(math.hypot(orientation.z, orientation.w), 1.0, abs_tol=1e-6)
        ):
            self._warn('Navigation goal rejected: invalid planar pose')
            return GoalResponse.REJECT
        missing = self._navigation_missing(require_auto_locked=True)
        if missing:
            self._warn(
                'Navigation goal rejected: ' + ', '.join(missing))
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _accept_goal(self, handle) -> None:
        goal = _Goal(dashboard=handle, result=Future())

        async def execute(_):
            return await goal.result

        handle.execute(execute)
        if self._admit_goal(handle.request) != GoalResponse.ACCEPT:
            steady_ns = time.monotonic_ns()
            handle.abort()
            goal.result.set_result(NavigateToPose.Result())
            self._log_goal_result(goal, GoalStatus.STATUS_ABORTED, None, steady_ns,
                                  reason='goal_rejected')
            return
        self._send(goal, handle.request)

    def _cancel_goal(self, handle) -> CancelResponse:
        if self._goal is None or self._goal.dashboard != handle:
            return CancelResponse.REJECT
        self._stop_goal('action_cancel_request')
        return CancelResponse.ACCEPT

    def _send(self, goal: _Goal, request) -> None:
        goal.authority = self._current_authority()
        self._goal = goal
        if self._downstream is None:
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                              reason='nav2_unavailable')
            return
        missing = self._navigation_missing(require_auto_locked=True)
        if missing:
            self._finish_goal(
                goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                reason='navigation_readiness_lost_before_send', detail=', '.join(missing),
            )
            self._warn('Navigation readiness lost before goal send: ' + ', '.join(missing))
            return

        def feedback(message):
            if goal.dashboard is not None and not goal.cancel and goal.dashboard.is_active:
                goal.dashboard.publish_feedback(message.feedback)

        if goal.authority is None or not self._fence.acquire():
            reason = 'collision_authority_missing' if goal.authority is None else 'goal_fence_unavailable'
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                              reason=reason)
            return
        goal.controller_start_timestamp_ns = time.time_ns()
        if not self._activate_goal_epoch(goal):
            self._fence.release()
            self._finish_goal(
                goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                reason='goal_epoch_unavailable',
            )
            return
        # Repeat the flush until the smoother acknowledges a zero under this
        # epoch. DDS does not order publications across the epoch and Twist topics.
        self._request_goal_smoother_zero(goal)
        try:
            pending = self._downstream.send_goal_async(request, feedback_callback=feedback)
        except Exception as exc:
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                              reason='nav2_dispatch_error', detail=str(exc))
            self._warn(f'Cannot request Nav2 goal: {exc}')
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
            self._fence.release()  # Backend explicitly rejected the request.
        except Exception as exc:
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                              reason='nav2_goal_response_error', detail=str(exc))
            self._warn(f'Cannot get Nav2 goal response: {exc}')
            return
        self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                          reason='nav2_goal_rejected')

    def _on_result(self, goal: _Goal, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._finish_goal(goal, GoalStatus.STATUS_ABORTED, NavigateToPose.Result(),
                              reason='nav2_result_error', detail=str(exc))
            self._warn(f'Cannot get Nav2 result: {exc}')
        else:
            if self._goal is goal and result.status in {
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
            }:
                self._terminal_fence_pending = True
            self._finish_goal(goal, result.status, result.result)

    def _finish_goal(
        self, goal: _Goal, status: int, result, reason: str | None = None,
        detail: str | None = None,
    ) -> None:
        if self._goal is not goal:
            return
        steady_ns = time.monotonic_ns()
        self._revoke_goal_epoch(goal)
        self._goal = None
        handoff_needed = goal.handle is not None or self._fence.owned
        self._handoff_pending = handoff_needed
        self._handoff_writer = self._smoother_writer_identity() if handoff_needed else None
        self._handoff_barrier_ns = time.time_ns() if handoff_needed else 0
        self._publish_velocity(Twist())
        if getattr(self, '_lifecycle_readiness_pub', None):
            self._publish_lifecycle_readiness()
        if goal.dashboard.is_cancel_requested:
            goal.dashboard.canceled()
        elif status == GoalStatus.STATUS_SUCCEEDED and not goal.cancel:
            goal.dashboard.succeed()
        else:
            goal.dashboard.abort()
        goal.result.set_result(result)
        if not goal.cancel:
            self._log_goal_result(goal, status, result, steady_ns, reason, detail)

    def _stop_goal(self, reason: str = 'supervisor_stop', detail: str | None = None) -> None:
        goal = self._goal
        if goal is not None and not goal.cancel:
            steady_ns = time.monotonic_ns()
            goal.cancel = True
            self._revoke_goal_epoch(goal)
            self._publish_velocity(Twist())
            if getattr(self, '_lifecycle_readiness_pub', None):
                self._publish_lifecycle_readiness()
            if goal.handle is not None:
                self._cancel_upstream(goal)
            self._log_goal_stop(goal, steady_ns, reason, detail)

    def _cancel_upstream(self, goal: _Goal) -> None:
        try:
            goal.handle.cancel_goal_async()
        except Exception as exc:
            self._warn(f'Cannot cancel Nav2 goal: {exc}')

    def _on_velocity(self, velocity: Twist, message_info=None) -> None:
        goal = self._goal
        now = time.monotonic()
        if goal is not None and not goal.cancel:
            if not self._verified_writer_unique():
                self._stop_goal('verified_velocity_writer_ambiguous')
            elif reason := goal.output_timeout(now):
                self._stop_goal(reason)
            elif not goal.smoother_zero_barrier_seen:
                info = message_info if isinstance(message_info, dict) else {}
                source_ns = info.get('source_timestamp', 0)
                writer = self._smoother_writer_identity()
                wall_ns = time.time_ns()
                is_zero = all(math.isfinite(value) and abs(value) <= 1e-9 for value in (
                    velocity.linear.x, velocity.linear.y, velocity.linear.z,
                    velocity.angular.x, velocity.angular.y, velocity.angular.z,
                ))
                if (is_zero and writer is not None and info.get('publisher_gid') == writer
                        and type(source_ns) is int
                        and source_ns > goal.controller_start_timestamp_ns
                        and source_ns > goal.smoother_last_source_ns
                        and 0 <= wall_ns - source_ns <= 1_000_000_000):
                    goal.smoother_last_source_ns = source_ns
                    goal.smoother_zero_barrier_seen = True
                # Any output before this zero belongs to the previous smoother
                # history or lacks enough evidence to be associated with this goal.
                self._publish_velocity(Twist())
                return
            elif goal.controller_output_started:
                info = message_info if isinstance(message_info, dict) else {}
                source_ns = info.get('source_timestamp', 0)
                writer = self._smoother_writer_identity()
                wall_ns = time.time_ns()
                if (writer is None or info.get('publisher_gid') != writer
                        or type(source_ns) is not int
                        or source_ns <= goal.controller_start_timestamp_ns
                        or source_ns <= goal.smoother_last_source_ns
                        or not 0 <= wall_ns - source_ns <= 1_000_000_000):
                    self._stop_goal('smoother_source_invalid')
                else:
                    goal.smoother_last_source_ns = source_ns
                    goal.smoother_output_at = now - (wall_ns - source_ns) / 1_000_000_000
        if goal is None and getattr(self, '_handoff_pending', False):
            is_zero = all(math.isfinite(value) and abs(value) <= 1e-9 for value in (
                velocity.linear.x, velocity.linear.y, velocity.linear.z,
                velocity.angular.x, velocity.angular.y, velocity.angular.z,
            ))
            writer = self._smoother_writer_identity()
            source_ns = (
                message_info.get('source_timestamp', 0) if isinstance(message_info, dict)
                else getattr(message_info, 'source_timestamp', 0)
            )
            actual_writer = (
                message_info.get('publisher_gid') if isinstance(message_info, dict)
                else getattr(message_info, 'publisher_gid', None)
            )
            wall_ns = time.time_ns()
            verified_zero = (
                is_zero and writer is not None and actual_writer == writer
                and type(source_ns) is int
                and self._handoff_barrier_ns <= source_ns <= wall_ns
            )
            terminal = getattr(self, '_terminal_fence_pending', False)
            if verified_zero and writer != self._handoff_writer:
                # The previous backend goal must be definitively terminal.
                # Observe the sole replacement, then require another zero that
                # was published after this new barrier before releasing the fence.
                if terminal and self._fence.owned and wall_ns - source_ns <= 1_000_000_000:
                    self._handoff_writer = writer
                    self._handoff_barrier_ns = wall_ns
            elif verified_zero:
                self._handoff_pending = False
                if terminal:
                    self._fence.release()
                    self._terminal_fence_pending = False
            self._publish_velocity(Twist())
            return
        if goal is None or goal.cancel:
            self._publish_velocity(Twist())
            return
        reason = None
        detail = None
        if self._link_fault:
            reason = 'drive_link_fault'
            detail = self._drive_state_detail()
        else:
            blocked, collision_reason, collision_detail = self._collision_state()
            if blocked:
                reason, detail = collision_reason or 'collision_authority_invalid', collision_detail
            elif time.monotonic() >= self._present_until:
                reason = 'operator_lease_expired'
        if reason is not None:
            self._stop_goal(reason, detail)
            self._publish_velocity(Twist())
            return
        if goal.handle is None or not goal.controller_output_started:
            self._publish_velocity(Twist())
            return
        missing = self._navigation_missing(require_auto_locked=True)
        if missing:
            self._stop_goal(
                'navigation_readiness_lost',
                '; '.join((*missing, self._drive_state_detail())),
            )
            self._publish_velocity(Twist())
            return
        # The smoother bounds each axis. Bound the vector and recovery motions
        # before Collision Monitor predicts the path and publishes /cmd_vel_navigation.
        x, y, yaw = velocity.linear.x, velocity.linear.y, velocity.angular.z
        if all(math.isfinite(value) for value in (x, y, yaw)):
            length = math.hypot(x, y)
            limit = MAX_LINEAR_MPS
            if length > limit:
                x, y = x * (limit / length), y * (limit / length)
            output = Twist()
            output.linear.x, output.linear.y = x, y
            yaw_limit = MAX_YAW_RADPS
            output.angular.z = max(-yaw_limit, min(yaw_limit, yaw))
            self._publish_velocity(output)
        else:
            self._publish_velocity(Twist())

    def _read_verified_velocity(self) -> None:
        goal = self._goal
        if goal is not None and not goal.cancel and not goal.smoother_zero_barrier_seen:
            self._request_goal_smoother_zero(goal)
        # An abort before FollowPath starts can leave an idle smoother silent.
        # Once the backend is definitively terminal, request only a zero while
        # waiting for the pinned smoother to acknowledge with its own fresh zero.
        if self._goal is None and self._handoff_pending and self._terminal_fence_pending:
            now = time.monotonic()
            if now >= getattr(self, '_smoother_stop_next_at', -math.inf):
                self._smoother_stop_next_at = now + 0.1
                self._smoother_verified.publish(GuardedVelocity(
                    goal_id=self._goal_epoch_id,
                    goal_generation=self._goal_epoch_generation,
                    velocity=Twist(),
                ))
        try:
            controller = self._velocity_source_reader.take(0)
            smoother = self._velocity_source_reader.take(1)
        except RuntimeError as exc:
            self._stop_goal('velocity_source_reader_fault', str(exc))
            self._publish_velocity(Twist())
            return
        if controller is not None:
            self._on_controller_velocity_with_info(*controller)
        if smoother is not None:
            self._on_velocity(*smoother)

    def _on_controller_velocity_with_info(self, velocity: Twist, message_info) -> None:
        """Track only fresh output from the controller_server DDS writer."""
        goal = self._goal
        if goal is None or goal.cancel:
            return
        now = time.monotonic()
        if reason := goal.output_timeout(now):
            self._stop_goal(reason)
            return
        writer = self._controller_writer_identity()
        source_ns = message_info.get('source_timestamp', 0) if isinstance(message_info, dict) else getattr(message_info, 'source_timestamp', 0)
        publisher_gid = message_info.get('publisher_gid') if isinstance(message_info, dict) else getattr(message_info, 'publisher_gid', None)
        wall_ns = time.time_ns()
        if (writer is None or publisher_gid != writer or type(source_ns) is not int
                or source_ns <= goal.controller_start_timestamp_ns
                or source_ns <= goal.controller_last_source_ns
                or not 0 <= wall_ns - source_ns <= 1_000_000_000):
            return
        values = (
            velocity.linear.x, velocity.linear.y, velocity.linear.z,
            velocity.angular.x, velocity.angular.y, velocity.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            return
        goal.controller_last_source_ns = source_ns
        if goal.controller_writer is not None and goal.controller_writer != writer:
            return
        goal.controller_writer = writer
        if (not goal.controller_output_started
                and all(abs(value) <= 1e-6 for value in (
                    velocity.linear.x, velocity.linear.y, velocity.angular.z,
                ))):
            return
        if not goal.controller_output_started:
            goal.smoother_output_at = now
        goal.controller_output_started = True
        goal.controller_output_at = now - (wall_ns - source_ns) / 1_000_000_000
        if goal.handle is not None:
            if goal.smoother_zero_barrier_seen:
                self._smoother_verified.publish(GuardedVelocity(
                    goal_id=goal.goal_id,
                    goal_generation=goal.goal_generation,
                    velocity=velocity,
                ))
            else:
                self._request_goal_smoother_zero(goal, now)

    def _controller_writer_identity(self):
        """Return the unique controller_server writer for cmd_vel_nav."""
        try:
            publishers = self.get_publishers_info_by_topic('/cmd_vel_nav')
        except (AttributeError, RuntimeError):
            return None
        matches = [
            publisher for publisher in publishers
            if publisher.node_name.rsplit('/', 1)[-1] == 'controller_server'
            and publisher.endpoint_gid
        ]
        if len(matches) != 1:
            return None
        return bytes(matches[0].endpoint_gid)

    def _smoother_writer_identity(self):
        """Return the sole real smoother writer, or fail closed if topology differs."""
        try:
            publishers = self.get_publishers_info_by_topic('/cmd_vel_smoothed')
        except (AttributeError, RuntimeError):
            return None
        if (len(publishers) != 1 or publishers[0].node_name != 'velocity_smoother'
                or not publishers[0].endpoint_gid):
            return None
        return bytes(publishers[0].endpoint_gid)

    def _verified_writer_unique(self):
        try:
            publishers = self.get_publishers_info_by_topic('/robot/nav2/controller_verified')
        except (AttributeError, RuntimeError):
            return False
        supervisors = [publisher for publisher in publishers if publisher.node_name == 'nav_supervisor']
        return len(supervisors) == 1 and bool(supervisors[0].endpoint_gid)

    def destroy_node(self) -> bool:
        """Destroy the action endpoints with their owning node."""
        reader = getattr(self, '_velocity_source_reader', None)
        if reader is not None:
            reader.close()
        if self._upstream is not None:
            self._upstream.destroy()
            self._downstream.destroy()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """Run the supervisor on a single executor thread."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    stop_requested = False
    previous_handlers = {}

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    try:
        # Let in-flight callbacks finish before invalidating the ROS context.
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.signal(signum, request_stop)
        node = NavSupervisor()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while not stop_requested and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
