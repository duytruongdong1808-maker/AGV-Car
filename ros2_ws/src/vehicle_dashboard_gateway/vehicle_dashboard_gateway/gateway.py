"""ROS 2 node backing the local mecanum robot dashboard."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future
import copy
from datetime import datetime
import math
from pathlib import Path
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .drive_state import DriveStateCache
from .exploration import ExplorationRun
from .frames import apply_ros_transform_2d, occupancy_grid_payload
from .frames import transform_to_pose_2d
from .frontier import GridSnapshot, is_path_clear, is_valid_viewpoint, select_viewpoint
from .hardware_status import HardwareStatusCache, map_base_path
from .lidar_motor import LidarMotorLink
from .navigation import NavigationLifecycle
from .safety import DASHBOARD_CMD_TOPIC, ROBOT_ROS_MAX_AGE, RosFreshnessGate
from .safety import TeleopSafety, TeleopWatchdog
from .safety import TransformStampTracker
from .transforms import try_laser_scan_to_points
from .web_server import DashboardWebServer


EXPLORATION_MAP_MAX_AGE = 3.0
EXPLORATION_SCAN_MAX_AGE = 1.5
EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS = 100_000_000
EXPLORATION_NAV2_LIFECYCLE_NODES = (
    'controller_server', 'smoother_server', 'planner_server', 'route_server',
    'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
    'waypoint_follower', 'docking_server',
)


class DashboardGateway(Node):
    def __init__(self) -> None:
        super().__init__('vehicle_dashboard_gateway')
        self.declare_parameter('static_directory', '')
        self.declare_parameter('robot_mode', 'simulation')
        self.declare_parameter('max_lidar_points', 360)
        self.declare_parameter('lidar_radar_url', '')
        self.declare_parameter('lidar_radar_token', '')
        self.declare_parameter('maps_directory', '~/maps')
        self.declare_parameter('explore_enabled', False)
        self.declare_parameter('explore_behavior_tree', '')
        self.declare_parameter('explore_clearance_m', 0.0)
        self.declare_parameter('explore_auto_save_on_complete', False)
        self.declare_parameter('explore_return_home_on_complete', False)

        mode = str(self.get_parameter('robot_mode').value)
        if mode not in {'simulation', 'robot'}:
            raise ValueError("robot_mode must be 'simulation' or 'robot'")
        self._mode = mode
        self._explore_enabled = bool(self.get_parameter('explore_enabled').value)
        self._explore_auto_save_on_complete = bool(
            self.get_parameter('explore_auto_save_on_complete').value
        )
        self._explore_return_home_on_complete = bool(
            self.get_parameter('explore_return_home_on_complete').value
        )
        if self._explore_auto_save_on_complete and not self._explore_enabled:
            raise ValueError('automatic map save on completion needs exploration enabled')
        if self._explore_return_home_on_complete and (
            not self._explore_enabled or mode != 'robot'
        ):
            raise ValueError(
                'automatic Return Home on completion requires enabled exploration and robot mode'
            )
        self._explore_behavior_tree = str(
            self.get_parameter('explore_behavior_tree').value
        )
        self._explore_clearance_m = float(
            self.get_parameter('explore_clearance_m').value
        )
        if not math.isfinite(self._explore_clearance_m) or self._explore_clearance_m < 0.0:
            raise ValueError('explore_clearance_m must be finite and nonnegative')
        if self._explore_enabled and (
            self._explore_clearance_m <= 0.0
            or not Path(self._explore_behavior_tree).is_file()
        ):
            raise ValueError('enabled exploration needs a valid clearance and behavior tree')
        self.drive_mode = 'manual'
        self._drive_boot_id: int | None = None
        self._max_lidar_points = int(self.get_parameter('max_lidar_points').value)
        if self._max_lidar_points <= 0 or self._max_lidar_points > 2000:
            raise ValueError('max_lidar_points must be in [1, 2000]')

        self._lock = threading.Lock()
        self._commands: deque[tuple[dict[str, Any], Future[dict[str, Any]]]] = deque()
        # With a 20 Hz timer, a 0.45 s watchdog guarantees the final zero is
        # published no later than 0.5 s after the last browser heartbeat.
        self._teleop = TeleopSafety(watchdog=TeleopWatchdog(timeout=0.45))
        if self._mode == 'robot':
            self._teleop.gate = RosFreshnessGate(ROBOT_ROS_MAX_AGE)
        self._last_seen: dict[str, float] = {}
        self._pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self._velocity = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self._map: dict[str, Any] = {
            'width': 0,
            'height': 0,
            'resolution': 0.0,
            'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'data': [],
        }
        self._map_revision = 0
        self._map_receipt = 0
        self._map_ros_stamp_ns: int | None = None
        self._lidar: list[dict[str, float]] = []
        self._controller_active = False
        self._localization_active = False
        self._map_base_stamp = TransformStampTracker()
        self._navigation = NavigationLifecycle()
        self._exploration = ExplorationRun()
        self._exploration_remaining_frontiers: int | None = None
        self._exploration_map_save_status = 'not_requested'
        self._exploration_map_save_message: str | None = None
        self._exploration_map_save_session_id = 0
        self._exploration_return_home_status = 'not_requested'
        self._exploration_return_home_message: str | None = None
        self._exploration_return_home_session_id = 0
        self._exploration_return_home_canceled = False
        self._exploration_return_home_plan_future: Any = None
        self._exploration_return_home_result_future: Any = None
        self._exploration_return_home_plan_handle: Any = None
        self._exploration_return_home_started_at = -math.inf
        self._exploration_return_home_map_revision = -1
        self._exploration_return_home_target: dict[str, float] | None = None
        self._exploration_session_counter = 0
        self._exploration_goal_futures: dict[Any, tuple[int, str]] = {}
        self._exploration_cancel_future: Any = None
        self._exploration_cancel_retry_at = -math.inf
        self._exploration_target_revision = -1
        self._goal_handle: Any = None
        self._motion_pending: set[Any] = set()
        self._mode_canceled_goals: set[Any] = set()
        self._return_start: Any = None
        self._stop_needed = False
        self._stop_response: Any = None
        self._stop_sent_at = -math.inf

        self._velocity_publisher = self.create_publisher(Twist, DASHBOARD_CMD_TOPIC, 10)
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._drive_auto_publisher = self.create_publisher(Bool, '/robot/drive/auto', map_qos)
        self._drive_auto_publisher.publish(Bool(data=False))
        tf_static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(
            JointState,
            '/joint_states',
            lambda _: self._seen('joint_states'),
            qos_profile_sensor_data,
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
            spin_thread=False,
            static_qos=tf_static_qos,
        )
        self.create_subscription(
            Clock,
            '/clock',
            lambda _: self._seen('clock'),
            qos_profile_sensor_data,
        )

        self._controllers = self.create_client(
            ListControllers,
            '/controller_manager/list_controllers',
        )
        self._amcl_state = self.create_client(GetState, '/amcl/get_state')
        self._controller_request: Any = None
        self._amcl_request: Any = None
        self._nav2_lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in EXPLORATION_NAV2_LIFECYCLE_NODES
        } if self._explore_enabled else {}
        self._nav2_lifecycle_pending: dict[str, Any] = {}
        self._nav2_lifecycle_requested_at: dict[str, float] = {}
        self._nav2_lifecycle_states: dict[str, bool] = {}
        self._nav2_lifecycle_updated_at: dict[str, float] = {}
        self._navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._compute_path_to_pose = (
            ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
            if self._explore_return_home_on_complete else None
        )

        if self._mode == 'robot':
            self._drive_state = DriveStateCache()
            self.create_subscription(String, '/robot/drive_state', self._on_drive_state, 1)
            self.create_subscription(String, '/robot/return_home_state', self._on_return_home, 1)
            self._drive_control = self.create_client(SetBool, '/robot/drive/set_armed')
            self._home_services = {
                'return_home': self.create_client(Trigger, '/robot/return_home/start'),
                'cancel_return_home': self.create_client(Trigger, '/robot/return_home/cancel'),
                'set_home': self.create_client(Trigger, '/robot/return_home/set_home'),
            }
            self._navigation_stop = self.create_client(Trigger, '/robot/navigation/stop')
            self._last_operator_at = -math.inf
            self._operator_publisher = self.create_publisher(Bool, '/robot/operator_present', 1)
            self.create_timer(0.2, self._publish_operator_presence)
            self._hardware_status = HardwareStatusCache()
            self.create_subscription(String, '/robot/hardware_status', self._on_hardware_status, 1)

        self._maps_directory = str(self.get_parameter('maps_directory').value)
        self._map_save_pending: tuple[float, Future] | None = None
        self._save_map_client = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self._serialize_map_client = self.create_client(
            SerializePoseGraph, '/slam_toolbox/serialize_map'
        )

        self.create_timer(0.05, self._control_tick)
        self.create_timer(0.1, self._transform_tick)
        self.create_timer(0.25, self._health_tick)

        # LiDAR motor control is a real-robot feature only; Gazebo has none.
        radar_url = str(self.get_parameter('lidar_radar_url').value)
        self._lidar_link: LidarMotorLink | None = None
        self._lidar_state: dict[str, Any] | None = None
        self._lidar_requests: deque[tuple[str, Future[dict[str, Any]]]] = deque()
        self._lidar_wake = threading.Event()
        self._lidar_stop = threading.Event()
        if self._mode == 'robot' and radar_url:
            self._lidar_link = LidarMotorLink(
                radar_url, str(self.get_parameter('lidar_radar_token').value)
            )

        static_directory = str(self.get_parameter('static_directory').value)
        self._web = DashboardWebServer(
            static_directory=static_directory,
            dispatch=self.dispatch,
            snapshot=self.snapshot,
            extra_messages=self._extra_messages,
        )
        self._web.start()
        if self._lidar_link is not None:
            threading.Thread(target=self._lidar_worker, daemon=True).start()
        self.get_logger().info('Dashboard gateway is listening on loopback only.')
        self.get_logger().info(f'Open the dashboard: {self._web.launch_url}')

    def _seen(self, source: str) -> None:
        with self._lock:
            self._last_seen[source] = time.monotonic()

    def _on_hardware_status(self, message: String) -> None:
        with self._lock:
            self._hardware_status.update(message.data, time.monotonic())

    def _on_drive_state(self, message: String) -> None:
        replaced = False
        with self._lock:
            now = time.monotonic()
            if self._drive_state.update(message.data, now):
                sample = self._drive_state.message(now)['payload']
                replaced = (self._drive_boot_id is not None
                            and self._drive_boot_id != sample['boot_id'])
                self._drive_boot_id = sample['boot_id']
                if self._drive_state.linked:
                    self._last_seen['drive_state'] = now
                else:
                    self._last_seen.pop('drive_state', None)
        if replaced:
            self._change_drive_mode('manual')
        self._reset_drive_mode_if_needed(now)

    def _reset_drive_mode_if_needed(self, now: float) -> None:
        if self._mode != 'robot' or self.drive_mode != 'auto':
            return
        sample = self._drive_state.message(now)['payload']
        with self._lock:
            freshness = dict(self._last_seen)
        if (sample is None or not sample['linked'] or not sample['armed']
                or sample['stop_reason'] == 'session_replaced'
                or not self._teleop.gate.is_fresh('scan', now, freshness)):
            self._change_drive_mode('manual')

    def _change_drive_mode(self, mode: str, *, cancel_operator_only: bool = False) -> None:
        if mode == 'manual':
            self._cancel_auto_return_home('Manual mode selected')
            self._invalidate_exploration('manual mode selected')
        if mode == self.drive_mode:
            return
        self.drive_mode = mode
        self._drive_auto_publisher.publish(Bool(data=mode == 'auto'))
        if mode == 'manual' and self._mode == 'robot' and not cancel_operator_only:
            self._stop_robot_motion()
        else:
            self._teleop.watchdog.stop(force=True)
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
            if mode == 'manual':
                self._mode_canceled_goals.update(self._motion_pending - {self._return_start})
                if self._goal_handle is not None:
                    self._handle_command({
                        'type': 'cancel_navigation', 'requestId': 'drive-mode',
                    }, Future())

    def _publish_operator_presence(self) -> None:
        present = self._web.has_clients
        if present:
            with self._lock:
                self._last_operator_at = time.monotonic()
        elif self.drive_mode == 'auto':
            # Nobody can watch Auto any more: give the PS4 back before any
            # return home starts. Cancel only the browser goal so the outage
            # policy can still trigger L1 and preserve an existing return.
            self._change_drive_mode('manual', cancel_operator_only=True)
        self._operator_publisher.publish(Bool(data=present))

    def _on_return_home(self, message: String) -> None:
        started = False
        with self._lock:
            now = time.monotonic()
            updated = self._drive_state.update_return_home(message.data, now)
            if updated and self._drive_state.returning_home(now):
                self._teleop.watchdog.stop()
                started = True
        if started:
            auto_return_pending = (
                getattr(self, '_exploration_return_home_status', None) == 'requesting'
                and getattr(self, '_return_start', None) is not None
                and not getattr(self, '_exploration_return_home_canceled', False)
            )
            if not auto_return_pending:
                self._cancel_auto_return_home('another Return Home started')
            self._invalidate_exploration('return home started')

    def _on_map(self, message: OccupancyGrid) -> None:
        stamp_ns = (
            message.header.stamp.sec * 1_000_000_000
            + message.header.stamp.nanosec
        )
        now_ros = self.get_clock().now().nanoseconds
        stamp_age_ns = now_ros - stamp_ns
        if (
            stamp_ns <= 0
            or stamp_age_ns < -EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS
            or stamp_age_ns > EXPLORATION_MAP_MAX_AGE * 1_000_000_000
        ):
            return
        try:
            payload = occupancy_grid_payload(message)
        except (TypeError, ValueError):
            self.get_logger().warning('Discarding map with invalid origin transform')
            return
        payload['data'] = tuple(payload['data'])
        with self._lock:
            self._last_seen['map'] = time.monotonic()
            self._map_receipt += 1
            self._map_ros_stamp_ns = stamp_ns
            if payload != self._map:
                self._map = payload
                self._map_revision += 1
            receipt = self._map_receipt
        self._exploration.observe_map(map_receipt=receipt, now=time.monotonic())

    def _on_scan(self, message: LaserScan) -> None:
        now_ros = self.get_clock().now().nanoseconds
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        stamp_age_ns = now_ros - stamp_ns
        if (
            message.header.frame_id.lstrip('/') != 'lidar_link'
            or not math.isfinite(message.scan_time) or message.scan_time <= 0.0
            or not math.isfinite(message.time_increment) or message.time_increment < 0.0
            or stamp_age_ns < -100_000_000 or stamp_age_ns > 1_500_000_000
        ):
            self._discard_scan()
            return
        points = try_laser_scan_to_points(
            message.ranges,
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
            max_points=self._max_lidar_points,
        )
        if points is None:
            self._discard_scan()
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                message.header.frame_id.lstrip('/'),
                Time.from_msg(message.header.stamp),
                timeout=Duration(seconds=0.02),
            )
            map_points = apply_ros_transform_2d(points, transform)
        except (TransformException, TypeError, ValueError):
            self._discard_scan()
            return
        with self._lock:
            self._lidar = map_points
            self._last_seen['scan'] = time.monotonic()

    def _discard_scan(self) -> None:
        """Clear stale map points and remove LiDAR from the control freshness gate."""
        with self._lock:
            self._lidar = []
            self._last_seen.pop('scan', None)

    def _on_odom(self, message: Odometry) -> None:
        twist = message.twist.twist
        velocity = (
            float(twist.linear.x),
            float(twist.linear.y),
            float(twist.angular.z),
        )
        if not all(math.isfinite(value) for value in velocity):
            self.get_logger().warning('Discarding odometry with non-finite velocity')
            return
        with self._lock:
            self._velocity = {
                'vx': velocity[0],
                'vy': velocity[1],
                'wz': velocity[2],
            }
            self._last_seen['odom'] = time.monotonic()

    def _transform_tick(self) -> None:
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time(),
                timeout=Duration(seconds=0.02),
            )
            pose = transform_to_pose_2d(transform)
        except (TransformException, TypeError, ValueError):
            return
        with self._lock:
            self._pose = pose
            if self._map_base_stamp.observe(
                transform.header.stamp.sec,
                transform.header.stamp.nanosec,
            ):
                self._last_seen['map_to_base'] = time.monotonic()

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            freshness = dict(self._last_seen)
            map_valid = (
                self._map['width'] > 0
                and self._map['height'] > 0
                and len(self._map['data'])
                == self._map['width'] * self._map['height']
            )
            teleop_ready = self._teleop.gate.ready(now, freshness)
            pose_fresh = self._teleop.gate.is_fresh(
                'map_to_base', now, freshness
            )
            odometry_fresh = self._teleop.gate.is_fresh(
                'odom', now, freshness
            )
            payload = {
                'mode': self._mode,
                'drive_mode': self.drive_mode,
                # Display validity depends on a usable map. Teleop readiness
                # remains a separate, stricter command gate below.
                'valid': map_valid,
                'stamp': int(time.time() * 1000),
                'pose': dict(self._pose) if pose_fresh else None,
                'velocity': dict(self._velocity) if odometry_fresh else None,
                'map': dict(self._map),
                'map_revision': self._map_revision,
                'lidar': copy.deepcopy(self._lidar),
                'health': {
                    'ros': teleop_ready,
                    'controller': (
                        self._teleop.gate.is_fresh('drive_state', now, freshness)
                        if self._mode == 'robot' else self._controller_active
                    ),
                    'odometry': odometry_fresh,
                    'lidar': now - freshness.get('scan', -math.inf) <= 1.5,
                    'localization': pose_fresh,
                    'amcl': self._localization_active,
                },
                'navigation': self._navigation.snapshot(),
            }
        return payload

    def dispatch(self, command: dict[str, Any]) -> Future[dict[str, Any]]:
        result: Future[dict[str, Any]] = Future()
        with self._lock:
            self._commands.append((command, result))
        return result

    @staticmethod
    def _twist(command: tuple[float, float, float]) -> Twist:
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = command
        return message

    def _control_tick(self) -> None:
        self._reset_drive_mode_if_needed(time.monotonic())
        queued: list[tuple[dict[str, Any], Future[dict[str, Any]]]] = []
        with self._lock:
            while self._commands:
                queued.append(self._commands.popleft())
        stop_types = {'soft_stop', 'drive_disarm'} if self._mode == 'robot' else {'soft_stop'}
        last_stop = max(
            (i for i, (cmd, _) in enumerate(queued) if cmd['type'] in stop_types), default=-1,
        )
        ordered = sorted(
            enumerate(queued), key=lambda entry: entry[1][0]['type'] not in stop_types,
        )
        for i, (command, future) in ordered:
            if future.cancelled():
                continue
            try:
                if i < last_stop and command['type'] in {
                    'teleop_heartbeat', 'drive_arm', 'return_home', 'navigate_goal',
                    'set_drive_mode', 'start_exploration',
                } and (self._mode == 'robot' or command['type'] in {
                    'teleop_heartbeat', 'set_drive_mode', 'start_exploration',
                }):
                    response = {'error': 'command superseded by Stop'}
                else:
                    response = self._handle_command(command, future)
            except Exception as exc:  # keep malformed/runtime failures off web loop
                self.get_logger().error(f'Dashboard command failed: {exc}')
                response = {'error': str(exc)}
            if response is not None and not future.done():
                future.set_result(response)

        self._supervise_exploration(time.monotonic())
        self._supervise_auto_return_home(time.monotonic())

        with self._lock:
            freshness = dict(self._last_seen)
        if self._stop_needed:
            self._request_navigation_stop()
            next_command = (0.0, 0.0, 0.0)
        else:
            next_command = self._teleop.poll(time.monotonic(), freshness)
        if next_command is not None:
            self._velocity_publisher.publish(self._twist(next_command))

    def _handle_command(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        kind = command['type']
        if kind == 'teleop_heartbeat' and self.drive_mode == 'auto':
            return {'error': 'teleop is disabled in Auto mode'}
        if kind == 'navigate_goal' and self.drive_mode == 'manual':
            return {'error': 'navigation goals need Auto mode'}
        if kind == 'start_exploration':
            if not self._explore_enabled:
                return {'error': 'autonomous mapping is disabled'}
            now = time.monotonic()
            readiness_error = self._exploration_readiness_error(now)
            if readiness_error is not None:
                return {'error': readiness_error}
            self._exploration_session_counter += 1
            if not self._exploration.start(
                session_id=self._exploration_session_counter,
                now=now,
                map_receipt=self._map_receipt,
            ):
                return {'error': 'an exploration session is already active'}
            self._exploration_remaining_frontiers = None
            self._exploration_map_save_status = 'not_requested'
            self._exploration_map_save_message = None
            self._exploration_map_save_session_id = self._exploration.session_id
            self._exploration_return_home_status = 'not_requested'
            self._exploration_return_home_message = None
            self._exploration_return_home_session_id = self._exploration.session_id
            self._exploration_return_home_canceled = False
            return {}
        if kind == 'cancel_exploration':
            if not self._explore_enabled:
                return {'error': 'autonomous mapping is disabled'}
            self._cancel_auto_return_home('operator canceled exploration')
            self._invalidate_exploration('operator canceled exploration')
            return {}
        if kind == 'pause_exploration':
            if not self._explore_enabled:
                return {'error': 'autonomous mapping is disabled'}
            if self._exploration.state == 'paused':
                return {}
            if not self._exploration.pause():
                return {'error': 'exploration is not running'}
            self._request_exploration_goal_cancel()
            return {}
        if kind == 'resume_exploration':
            if not self._explore_enabled:
                return {'error': 'autonomous mapping is disabled'}
            if self._exploration.state != 'paused':
                return {'error': 'exploration is not paused'}
            readiness_error = self._exploration_readiness_error(
                time.monotonic(), for_start=True,
            )
            if readiness_error is not None:
                return {'error': readiness_error}
            if not self._exploration.resume(now=time.monotonic()):
                return {'error': self._exploration.reason or 'exploration cannot resume'}
            return {}
        exploration = getattr(self, '_exploration', None)
        if kind == 'navigate_goal' and exploration is not None and exploration.state in {
            'running', 'stopping', 'paused',
        }:
            return {'error': 'navigation is owned by autonomous mapping'}
        if kind == 'set_drive_mode':
            if command['mode'] == 'auto':
                if self._stop_needed:
                    return {'error': 'waiting for navigation to stop'}
                if self._mode == 'robot':
                    now = time.monotonic()
                    sample = self._drive_state.message(now)['payload']
                    if (sample is None or not sample['linked'] or not sample['armed']
                            or sample['stop_reason'] == 'session_replaced'):
                        return {'error': 'Auto mode needs a linked and armed drive'}
                    with self._lock:
                        freshness = dict(self._last_seen)
                    if not self._teleop.gate.is_fresh('scan', now, freshness):
                        return {'error': 'Auto mode needs fresh LiDAR data'}
                    if self._return_start is not None or self._drive_state.returning_home(now):
                        return {'error': 'return home is in progress'}
            self._change_drive_mode(command['mode'])
            return {}
        if self._stop_needed and kind in {
            'teleop_heartbeat', 'drive_arm', 'return_home', 'navigate_goal',
            'start_exploration',
        }:
            return {'error': 'waiting for navigation to stop'}
        if kind == 'teleop_heartbeat':
            now = time.monotonic()
            with self._lock:
                if self._mode == 'robot' and self._drive_state.returning_home(now):
                    return {'error': 'return home is in progress'}
                freshness = dict(self._last_seen)
            missing = self._teleop.heartbeat(
                now,
                (command['vx'], command['vy'], command['wz']),
                command['deadman'],
                freshness,
            )
            if missing:
                return {'error': 'required ROS input stale: ' + ', '.join(missing)}
            return {}
        if kind == 'lidar_motor':
            if self._lidar_link is None:
                return {'error': 'LiDAR motor control is not configured'}
            with self._lock:
                self._lidar_requests.append((command['action'], completion))
            self._lidar_wake.set()
            return None
        if kind == 'save_map':
            return self._save_map(completion)
        if kind in {'drive_arm', 'drive_disarm'}:
            if self._mode != 'robot':
                return {'error': 'drive control is available on the real robot'}
            if kind == 'drive_disarm':
                if self.drive_mode == 'auto':
                    self._change_drive_mode('manual')
                else:
                    self._stop_robot_motion()
            return self._request_service(
                self._drive_control, SetBool.Request(data=kind == 'drive_arm'), completion,
            )
        if kind in {'return_home', 'cancel_return_home', 'set_home'}:
            if self._mode != 'robot':
                return {'error': 'return home is available on the real robot'}
            self._cancel_auto_return_home(
                f'operator requested {kind.replace("_", " ")}',
            )
            if kind == 'return_home':
                self._invalidate_exploration('return home requested')
            if self._return_start is not None:
                if kind == 'return_home':
                    return {'error': 'a return home request is already in progress'}
                if kind == 'cancel_return_home':
                    self._stop_robot_motion()
            return self._request_service(
                self._home_services[kind], Trigger.Request(), completion, kind == 'return_home',
            )
        if kind in {'soft_stop', '_disconnect_stop'}:
            self._cancel_auto_return_home('operator stopped navigation')
            self._invalidate_exploration('operator stopped navigation')
            if kind == 'soft_stop' and self.drive_mode == 'auto':
                self._change_drive_mode('manual')
            elif kind == 'soft_stop' and self._mode == 'robot':
                self._stop_robot_motion()
            else:
                self._teleop.watchdog.stop(force=kind == 'soft_stop')
            return {}
        if kind == 'navigate_goal':
            return self._send_navigation_goal(command, completion)
        if kind == 'cancel_navigation':
            if exploration is not None and exploration.state in {
                'running', 'stopping', 'paused',
            }:
                self._invalidate_exploration('operator canceled exploration')
                return {}
            with self._lock:
                error = self._navigation.begin_cancel(command['requestId'])
                goal_handle = self._goal_handle
            if error is not None or goal_handle is None:
                return {'error': error or 'no active navigation goal'}
            try:
                cancel_future = goal_handle.cancel_goal_async()
            except Exception as exc:
                with self._lock:
                    self._navigation.cancel_response(False)
                return {'error': f'failed to request Nav2 cancellation: {exc}'}
            cancel_future.add_done_callback(
                lambda result: self._on_cancel_response(result, completion)
            )
            return None
        return {'error': 'unsupported command'}

    def _exploration_grid(self) -> GridSnapshot | None:
        grid = self._map
        try:
            origin = grid['origin']
            return GridSnapshot(
                width=grid['width'],
                height=grid['height'],
                resolution=grid['resolution'],
                origin_x=origin['x'],
                origin_y=origin['y'],
                origin_yaw=origin['yaw'],
                cells=tuple(grid['data']),
            )
        except (KeyError, TypeError):
            return None

    def _exploration_readiness_error(
        self,
        now: float,
        *,
        for_start: bool = False,
    ) -> str | None:
        if not self._explore_enabled:
            return 'autonomous mapping is disabled'
        if self.drive_mode != 'auto':
            return 'Auto mode is required'
        if not self._web.has_clients:
            return 'an operator dashboard must remain connected'
        if self._stop_needed:
            return 'waiting for navigation to stop'
        if self._return_start is not None:
            return 'return home is in progress'
        if not self._navigate.server_is_ready():
            return 'Nav2 navigate_to_pose action is unavailable'
        if for_start and self._navigation.state in {'pending', 'active', 'canceling'}:
            return 'another navigation goal is in progress'
        if self._explore_enabled and not self._nav2_lifecycle_ready(now):
            return 'Nav2 lifecycle servers are not all active'

        with self._lock:
            freshness = dict(self._last_seen)
            map_snapshot = dict(self._map)
            map_stamp_ns = self._map_ros_stamp_ns
        if not self._teleop.gate.is_fresh('odom', now, freshness):
            return 'odometry is stale'
        if not self._teleop.gate.is_fresh('map_to_base', now, freshness):
            return 'map to base transform is stale'
        if now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE:
            return 'LiDAR scan is stale'
        if now - freshness.get('map', -math.inf) > EXPLORATION_MAP_MAX_AGE:
            return 'map is stale'
        if map_stamp_ns is None:
            return 'map has no valid ROS timestamp'
        map_age_ns = self.get_clock().now().nanoseconds - map_stamp_ns
        if (
            map_age_ns < -EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS
            or map_age_ns > EXPLORATION_MAP_MAX_AGE * 1_000_000_000
        ):
            return 'map has a stale ROS timestamp'
        width = map_snapshot['width']
        height = map_snapshot['height']
        cells = map_snapshot['data']
        if (
            width <= 0 or height <= 0 or len(cells) != width * height
            or not any(cell == 0 for cell in cells)
        ):
            return 'map does not contain usable known free space'

        if self._mode == 'simulation':
            if not self._teleop.gate.is_fresh('controller', now, freshness):
                return 'drive controller is not active'
        else:
            drive = self._drive_state.message(now)['payload']
            if (
                drive is None or not drive['linked'] or not drive['armed']
                or not drive['auto_locked'] or drive['stop_reason'] != 'none'
            ):
                return 'real robot drive is not linked, armed and Auto locked'
            if drive['returning_home']:
                return 'return home is in progress'
        return None

    def _nav2_lifecycle_ready(self, now: float) -> bool:
        if not self._nav2_lifecycle_clients:
            return False
        return all(
            self._nav2_lifecycle_states.get(name) is True
            and now - self._nav2_lifecycle_updated_at.get(name, -math.inf) <= 1.0
            for name in EXPLORATION_NAV2_LIFECYCLE_NODES
        )

    def _invalidate_exploration(
        self,
        reason: str,
        *,
        terminal_state: str = 'stopped',
    ) -> None:
        exploration = getattr(self, '_exploration', None)
        if exploration is not None and exploration.stop(
            reason, terminal_state=terminal_state,
        ):
            self._request_exploration_goal_cancel()

    def _request_exploration_goal_cancel(self) -> None:
        request_id = self._exploration.current_goal_id
        if (
            request_id is None
            or self._exploration.state != 'stopping'
            or self._exploration.goal_pending
            or self._goal_handle is None
            or self._navigation.goal_request_id != request_id
            or self._exploration_cancel_future is not None
            or time.monotonic() < self._exploration_cancel_retry_at
        ):
            return
        session_id = self._exploration.session_id
        if self._navigation.state == 'active':
            error = self._navigation.begin_cancel(f'exploration-stop-{session_id}')
            if error is not None:
                return
        elif self._navigation.state != 'canceling':
            return
        try:
            future = self._goal_handle.cancel_goal_async()
        except Exception as exc:
            self._navigation.cancel_response(False)
            self._exploration_cancel_retry_at = time.monotonic() + 0.25
            self.get_logger().warning(f'Exploration goal cancellation failed: {exc}')
            return
        self._exploration_cancel_future = future
        future.add_done_callback(
            lambda response: self._on_exploration_cancel_response(
                response, session_id, request_id,
            )
        )

    def _on_exploration_cancel_response(
        self,
        future: Any,
        session_id: int,
        request_id: str,
    ) -> None:
        if future is not self._exploration_cancel_future:
            return
        self._exploration_cancel_future = None
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        if (
            self._exploration.session_id != session_id
            or self._exploration.current_goal_id != request_id
        ):
            return
        self._navigation.cancel_response(accepted)
        if accepted:
            self._exploration_cancel_retry_at = math.inf
        else:
            self._exploration_cancel_retry_at = time.monotonic() + 0.25

    def _supervise_exploration(self, now: float) -> None:
        run = getattr(self, '_exploration', None)
        if run is None or not getattr(self, '_explore_enabled', False) or not run.active:
            return
        readiness_error = self._exploration_readiness_error(now)
        if readiness_error is not None:
            self._invalidate_exploration(readiness_error)
        if run.tick(now=now):
            self._request_exploration_goal_cancel()
        if run.state == 'stopping':
            self._request_exploration_goal_cancel()
            return
        if run.state != 'running':
            return

        request_id = run.current_goal_id
        viewpoint = run.current_viewpoint
        if request_id is not None:
            if (
                viewpoint is not None
                and self._map_revision != self._exploration_target_revision
            ):
                grid = self._exploration_grid()
                if grid is None or not is_valid_viewpoint(
                    grid, (viewpoint.x, viewpoint.y), self._explore_clearance_m,
                ):
                    self._invalidate_exploration(
                        'selected viewpoint became unsafe', terminal_state='blocked',
                    )
                    self._request_exploration_goal_cancel()
                else:
                    self._exploration_target_revision = self._map_revision
            return
        if not run.selection_due:
            return

        grid = self._exploration_grid()
        if grid is None:
            run.block('map is invalid')
            return
        selection = select_viewpoint(
            grid,
            (self._pose['x'], self._pose['y']),
            self._explore_clearance_m,
            run.attempted_xy,
        )
        if selection.outcome == 'no_frontier':
            self._exploration_remaining_frontiers = 0
            self._complete_exploration()
            return
        self._exploration_remaining_frontiers = getattr(
            selection, 'remaining_frontiers', None,
        )
        if selection.viewpoint is None:
            reason = {
                'unsafe_start': 'robot pose has insufficient map clearance',
                'blocked': 'no reachable safe frontier viewpoint remains',
                'invalid_map': 'map is invalid for frontier selection',
            }.get(selection.outcome, 'frontier selection failed')
            run.block(reason)
            return

        goal = selection.viewpoint
        goal_id = f'explore-{run.session_id}-{run.attempts + 1}'
        if not run.begin_goal(goal, goal_id, now):
            return
        self._exploration_target_revision = self._map_revision
        result = self._send_navigation_goal(
            {'type': 'navigate_goal', 'requestId': goal_id,
             'x': goal.x, 'y': goal.y, 'yaw': goal.yaw},
            Future(),
            behavior_tree=self._explore_behavior_tree,
            exploration_session_id=run.session_id,
        )
        if result is not None:
            run.goal_response(goal_id, accepted=False)

    def _complete_exploration(self) -> None:
        """Complete in place and optionally save the map/pose graph once."""
        run = getattr(self, '_exploration', None)
        if run is None:
            return
        run.complete('No reachable unexplored area')
        if run.state != 'completed':
            return
        session_id = run.session_id
        self._exploration_return_home_status = 'not_requested'
        self._exploration_return_home_message = None
        self._exploration_return_home_session_id = session_id
        self._exploration_return_home_canceled = False
        if not getattr(self, '_explore_auto_save_on_complete', False):
            self._begin_auto_return_home(session_id)
            return
        completion: Future[dict[str, Any]] = Future()
        self._exploration_map_save_status = 'saving'
        self._exploration_map_save_message = None
        self._exploration_map_save_session_id = session_id
        result = self._save_map(completion)
        if result is not None:
            self._on_exploration_map_saved_result(result, session_id)
            return
        completion.add_done_callback(
            lambda future: self._on_exploration_map_saved(future, session_id)
        )

    def _on_exploration_map_saved(
        self, future: Future[dict[str, Any]], session_id: int,
    ) -> None:
        try:
            result = future.result()
        except Exception as exc:
            result = {'error': f'automatic map save failed: {exc}'}
        self._on_exploration_map_saved_result(result, session_id)

    def _on_exploration_map_saved_result(
        self, result: dict[str, Any], session_id: int,
    ) -> None:
        if (
            session_id != getattr(self, '_exploration_map_save_session_id', None)
            or session_id != self._exploration.session_id
        ):
            return
        error = result.get('error')
        self._exploration_map_save_status = 'failed' if error else 'saved'
        self._exploration_map_save_message = (
            str(error) if error else 'Map and pose graph saved'
        )
        self._begin_auto_return_home(session_id)

    def _begin_auto_return_home(self, session_id: int) -> None:
        if not getattr(self, '_explore_return_home_on_complete', False):
            return
        error, home = self._auto_return_home_preflight(session_id)
        if error is not None or home is None:
            self._set_auto_return_home_status(
                'skipped', error or 'no valid Home pose is available', session_id,
            )
            return
        client = getattr(self, '_compute_path_to_pose', None)
        if client is None or not client.server_is_ready():
            self._set_auto_return_home_status(
                'skipped', 'Nav2 path planner is unavailable', session_id,
            )
            return
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = home['x']
        goal.goal.pose.position.y = home['y']
        half_yaw = home['yaw'] * 0.5
        goal.goal.pose.orientation.z = math.sin(half_yaw)
        goal.goal.pose.orientation.w = math.cos(half_yaw)
        goal.use_start = False
        self._exploration_return_home_target = dict(home)
        self._exploration_return_home_map_revision = self._map_revision
        self._exploration_return_home_started_at = time.monotonic()
        self._exploration_return_home_plan_handle = None
        self._exploration_return_home_result_future = None
        self._set_auto_return_home_status(
            'planning', 'checking a known-free path to Home', session_id,
        )
        try:
            future = client.send_goal_async(goal)
        except Exception as exc:
            self._set_auto_return_home_status(
                'failed', f'could not request a path to Home: {exc}', session_id,
            )
            return
        self._exploration_return_home_plan_future = future
        future.add_done_callback(
            lambda response: self._on_auto_return_home_plan_response(
                response, session_id,
            )
        )

    def _auto_return_home_preflight(
        self, session_id: int,
    ) -> tuple[str | None, dict[str, float] | None]:
        if (
            self._exploration.session_id != session_id
            or self._exploration.state != 'completed'
            or self._exploration_return_home_canceled
        ):
            return 'exploration or Return Home was canceled', None
        if self._mode != 'robot' or not self._web.has_clients:
            return 'a connected real-robot operator is required', None
        now = time.monotonic()
        readiness_error = self._exploration_readiness_error(now, for_start=True)
        if readiness_error is not None:
            return readiness_error, None
        drive = self._drive_state.message(now)['payload']
        if (
            drive is None or not drive['linked'] or not drive['armed']
            or not drive['auto_locked'] or drive['stop_reason'] != 'none'
            or drive['returning_home']
        ):
            return 'robot drive is not linked, armed and Auto locked', None
        home = drive['home']
        if (
            not isinstance(home, dict) or set(home) != {'x', 'y', 'yaw'}
            or not all(
                isinstance(home[name], (int, float))
                and math.isfinite(home[name]) for name in ('x', 'y', 'yaw')
            )
        ):
            return 'no fresh Home pose is available', None
        if not self._home_services['return_home'].service_is_ready():
            return 'Return Home service is unavailable', None
        grid = self._exploration_grid()
        if grid is None or not is_valid_viewpoint(
            grid, (home['x'], home['y']), self._explore_clearance_m,
        ):
            return 'Home is not in known free map with footprint clearance', None
        return None, {name: float(home[name]) for name in ('x', 'y', 'yaw')}

    def _on_auto_return_home_plan_response(
        self, future: Any, session_id: int,
    ) -> None:
        if future is not self._exploration_return_home_plan_future:
            return
        self._exploration_return_home_plan_future = None
        try:
            handle = future.result()
        except Exception as exc:
            if self._exploration_return_home_canceled:
                return
            self._set_auto_return_home_status(
                'failed', f'Nav2 path planning failed: {exc}', session_id,
            )
            return
        if self._exploration_return_home_canceled:
            if handle.accepted:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            return
        if not handle.accepted:
            self._set_auto_return_home_status(
                'failed', 'Nav2 rejected the Home path request', session_id,
            )
            return
        self._exploration_return_home_plan_handle = handle
        result_future = handle.get_result_async()
        self._exploration_return_home_result_future = result_future
        result_future.add_done_callback(
            lambda response: self._on_auto_return_home_plan_result(
                response, session_id,
            )
        )

    def _on_auto_return_home_plan_result(
        self, future: Any, session_id: int,
    ) -> None:
        if future is not self._exploration_return_home_result_future:
            return
        self._exploration_return_home_result_future = None
        self._exploration_return_home_plan_handle = None
        if self._exploration_return_home_canceled:
            return
        if time.monotonic() - self._exploration_return_home_started_at > 5.0:
            self._set_auto_return_home_status(
                'skipped', 'Home path check timed out', session_id,
            )
            return
        try:
            result = future.result().result
        except Exception as exc:
            self._set_auto_return_home_status(
                'failed', f'Nav2 path planning failed: {exc}', session_id,
            )
            return
        if result.error_code != ComputePathToPose.Result.NONE:
            message = result.error_msg or f'Nav2 could not plan the Home path ({result.error_code})'
            self._set_auto_return_home_status('skipped', message, session_id)
            return
        home = self._exploration_return_home_target
        error, current_home = self._auto_return_home_preflight(session_id)
        if error is not None or current_home is None:
            self._set_auto_return_home_status(
                'skipped', error or 'Home pose became unavailable', session_id,
            )
            return
        if (
            self._map_revision != self._exploration_return_home_map_revision
            or home is None
            or any(abs(current_home[name] - home[name]) > 1e-6 for name in home)
        ):
            self._set_auto_return_home_status(
                'skipped', 'map or Home pose changed during the path check', session_id,
            )
            return
        grid = self._exploration_grid()
        path_xy = tuple(
            (pose.pose.position.x, pose.pose.position.y)
            for pose in result.path.poses
        )
        if grid is None or not is_path_clear(
            grid, path_xy, self._explore_clearance_m,
        ):
            self._set_auto_return_home_status(
                'skipped', 'planned Home path leaves known free space or clearance',
                session_id,
            )
            return
        completion: Future[dict[str, Any]] = Future()
        self._set_auto_return_home_status(
            'requesting', 'safe Home path found; requesting Return Home', session_id,
        )
        response = self._request_service(
            self._home_services['return_home'], Trigger.Request(), completion,
            starts_return=True,
        )
        if response is not None:
            self._set_auto_return_home_status('failed', response['error'], session_id)
            return
        completion.add_done_callback(
            lambda result: self._on_auto_return_home_requested(result, session_id)
        )

    def _on_auto_return_home_requested(
        self, future: Future[dict[str, Any]], session_id: int,
    ) -> None:
        try:
            result = future.result()
        except Exception as exc:
            result = {'error': f'Return Home request failed: {exc}'}
        if result.get('error'):
            self._set_auto_return_home_status('failed', result['error'], session_id)
        else:
            self._set_auto_return_home_status(
                'requested', 'Return Home was admitted by the robot supervisor',
                session_id,
            )

    def _set_auto_return_home_status(
        self, status: str, message: str, session_id: int,
    ) -> None:
        if session_id != self._exploration_return_home_session_id:
            return
        self._exploration_return_home_status = status
        self._exploration_return_home_message = message

    def _supervise_auto_return_home(self, now: float) -> None:
        """Cancel a pending path check promptly when readiness is lost."""
        if getattr(self, '_exploration_return_home_status', None) != 'planning':
            return
        if now - self._exploration_return_home_started_at > 5.0:
            self._cancel_auto_return_home('Home path check timed out')
            return
        session_id = self._exploration_return_home_session_id
        error = self._exploration_readiness_error(now, for_start=True)
        if error is not None:
            self._cancel_auto_return_home(error)
            return
        if self._map_revision != self._exploration_return_home_map_revision:
            self._cancel_auto_return_home('map changed during the Home path check')
            return
        drive = self._drive_state.message(now)['payload']
        home = drive['home'] if drive is not None else None
        target = self._exploration_return_home_target
        if (
            target is None or not isinstance(home, dict)
            or set(home) != {'x', 'y', 'yaw'}
            or not all(
                isinstance(home[name], (int, float)) and math.isfinite(home[name])
                for name in ('x', 'y', 'yaw')
            )
            or any(abs(float(home[name]) - target[name]) > 1e-6 for name in target)
        ):
            self._cancel_auto_return_home('Home pose changed during the path check')

    def _cancel_auto_return_home(self, reason: str) -> None:
        if not getattr(self, '_explore_return_home_on_complete', False):
            return
        if self._exploration_return_home_status not in {'checking', 'planning', 'requesting'}:
            return
        self._exploration_return_home_canceled = True
        handle = self._exploration_return_home_plan_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self._set_auto_return_home_status(
            'skipped', reason, self._exploration_return_home_session_id,
        )

    def _request_service(
        self, client: Any, request: Any, completion: Future[dict[str, Any]],
        starts_return: bool = False,
    ) -> dict[str, Any] | None:
        if not client.service_is_ready():
            return {'error': f'{client.srv_name} service is unavailable'}
        if completion.set_running_or_notify_cancel():
            response = client.call_async(request)
            if starts_return:
                self._return_start = response
                self._motion_pending.add(response)
            response.add_done_callback(
                lambda result: self._on_service_response(result, completion)
            )
        return None

    def _on_service_response(self, future: Any, completion: Future[dict[str, Any]]) -> None:
        try:
            result = future.result()
            response = {}
            if not result.success:
                response = {'error': result.message or 'service request failed'}
        except Exception as exc:
            response = {'error': f'service request failed: {exc}'}
        if self._motion_response(future):
            response = {'error': 'command superseded by Stop'}
        completion.set_result(response)

    def _stop_robot_motion(self) -> None:
        self._cancel_auto_return_home('robot navigation stopped')
        self._invalidate_exploration('robot navigation stopped')
        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        now = time.monotonic()
        if (self._navigation_stop.service_is_ready() or self._motion_pending
                or self._goal_handle is not None or self._drive_state.returning_home(now)
                or self._drive_state.armed(now)):
            self._stop_needed = True
            self._request_navigation_stop(force=True)

    def _request_navigation_stop(self, *, force: bool = False) -> None:
        now = time.monotonic()
        pending = self._stop_response
        if pending is not None and (
            force or (not pending.done() and now - self._stop_sent_at >= 2.0)
        ):
            self._stop_response = None
            if not pending.done():
                pending.cancel()
        if self._stop_response is None and self._navigation_stop.service_is_ready():
            try:
                response = self._navigation_stop.call_async(Trigger.Request())
            except Exception as exc:
                self._stop_response = None
                self.get_logger().warning(f'Cannot request navigation stop: {exc}')
                return
            self._stop_response = response
            self._stop_sent_at = now
            response.add_done_callback(self._on_navigation_stop)

    def _on_navigation_stop(self, future: Any) -> None:
        if future is not self._stop_response:
            return
        try:
            success = future.result().success
            if success and self._motion_pending:
                return  # Wait for the in-flight response before repeating the stop.
            self._stop_needed = not success
        except Exception as exc:
            self.get_logger().warning(f'Navigation stop request failed: {exc}')
        self._stop_response = None

    def _motion_response(self, future: Any) -> bool:
        if future not in self._motion_pending:
            return False
        self._motion_pending.remove(future)
        if future is self._return_start:
            self._return_start = None
        superseded = self._stop_needed
        if superseded:
            # A start may have reached ROS after the first stop. Keep
            # publishing mux-priority zero until the follow-up stops it.
            self._request_navigation_stop(force=True)
        return superseded

    def _save_map(self, completion: Future[dict[str, Any]]) -> dict[str, Any] | None:
        now = time.monotonic()
        if self._map_save_pending is not None:
            started, pending = self._map_save_pending
            if now - started < 15.0 and not pending.done():
                return {'error': 'a map save is already in progress'}
        if not self._save_map_client.service_is_ready():
            return {'error': '/slam_toolbox/save_map service is unavailable'}
        if not self._serialize_map_client.service_is_ready():
            return {'error': '/slam_toolbox/serialize_map service is unavailable'}
        # Directory creation can block on disk. Keep it off the executor and web loop.
        if completion.set_running_or_notify_cancel():
            self._map_save_pending = (now, completion)
            threading.Thread(target=self._start_map_save, args=(completion,), daemon=True).start()
        return None

    def _start_map_save(self, completion: Future[dict[str, Any]]) -> None:
        try:
            base_path = Path(map_base_path(self._maps_directory, datetime.now())).absolute()
            base_path.parent.mkdir(parents=True, exist_ok=True)
        except (OSError, RuntimeError, ValueError) as exc:
            completion.set_result({'error': f'failed to create maps directory: {exc}'})
            return
        try:
            request = SaveMap.Request()
            request.name.data = str(base_path)
            future = self._save_map_client.call_async(request)
            future.add_done_callback(
                lambda response: self._on_map_saved(response, str(base_path), completion)
            )
        except Exception as exc:
            completion.set_result({'error': f'failed to call /slam_toolbox/save_map: {exc}'})

    def _on_map_saved(
        self, future: Any, base_path: str, completion: Future[dict[str, Any]]
    ) -> None:
        try:
            result = future.result().result
            if result == SaveMap.Response.RESULT_NO_MAP_RECEIEVD:
                completion.set_result({'error': 'slam_toolbox has no map to save yet'})
                return
            if result != SaveMap.Response.RESULT_SUCCESS:
                completion.set_result({'error': f'failed to write map image and YAML ({result})'})
                return
            if not self._serialize_map_client.service_is_ready():
                completion.set_result({
                    'error': '/slam_toolbox/serialize_map service is unavailable',
                })
                return
            request = SerializePoseGraph.Request()
            request.filename = base_path
            serialized = self._serialize_map_client.call_async(request)
            serialized.add_done_callback(
                lambda response: self._on_map_serialized(response, completion)
            )
        except Exception as exc:
            completion.set_result({'error': f'map save service failed: {exc}'})

    def _on_map_serialized(self, future: Any, completion: Future[dict[str, Any]]) -> None:
        try:
            result = future.result().result
        except Exception as exc:
            completion.set_result({'error': f'pose graph serialization failed: {exc}'})
            return
        if result == SerializePoseGraph.Response.RESULT_SUCCESS:
            completion.set_result({})
        else:
            completion.set_result({'error': f'failed to write pose graph ({result})'})

    def _send_navigation_goal(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
        *,
        behavior_tree: str = '',
        exploration_session_id: int | None = None,
    ) -> dict[str, Any] | None:
        if not self._navigate.server_is_ready():
            return {'error': 'Nav2 navigate_to_pose action is unavailable'}
        with self._lock:
            error = self._navigation.begin_goal(command['requestId'])
        if error is not None:
            return {'error': error}
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = command['x']
        goal.pose.pose.position.y = command['y']
        half_yaw = command['yaw'] * 0.5
        goal.pose.pose.orientation.z = math.sin(half_yaw)
        goal.pose.pose.orientation.w = math.cos(half_yaw)
        goal.behavior_tree = behavior_tree
        try:
            future = self._navigate.send_goal_async(
                goal,
                feedback_callback=self._on_nav_feedback,
            )
        except Exception as exc:
            with self._lock:
                return self._navigation.goal_response(False, str(exc))
        self._motion_pending.add(future)
        if exploration_session_id is not None:
            self._exploration_goal_futures[future] = (
                exploration_session_id, command['requestId'],
            )
        future.add_done_callback(
            lambda response: self._on_goal_response(response, completion)
        )
        return None

    def _on_goal_response(
        self,
        future: Any,
        completion: Future[dict[str, Any]],
    ) -> None:
        exploration_owner = getattr(self, '_exploration_goal_futures', {}).pop(
            future, None,
        )
        canceled_for_mode = future in self._mode_canceled_goals
        self._mode_canceled_goals.discard(future)
        superseded = self._motion_response(future)
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Nav2 rejected dashboard goal: {exc}')
            with self._lock:
                response = self._navigation.goal_response(False, str(exc))
            if exploration_owner is not None:
                self._exploration.goal_response(
                    exploration_owner[1], accepted=False,
                )
            if not completion.done():
                completion.set_result(response)
            return
        if not handle.accepted:
            with self._lock:
                response = self._navigation.goal_response(False)
            if exploration_owner is not None:
                self._exploration.goal_response(
                    exploration_owner[1], accepted=False,
                )
            if not completion.done():
                completion.set_result(response)
            return
        with self._lock:
            self._goal_handle = handle
            response = self._navigation.goal_response(True)
        cancel_for_exploration = False
        if exploration_owner is not None:
            session_id, request_id = exploration_owner
            if self._exploration.session_id == session_id:
                cancel_for_exploration = self._exploration.goal_response(
                    request_id, accepted=True,
                )
        if not completion.done():
            completion.set_result(
                {'error': 'command superseded by Stop'} if superseded else
                {'error': 'command superseded by Manual mode'} if canceled_for_mode else response
            )
        if cancel_for_exploration:
            self._request_exploration_goal_cancel()
        elif canceled_for_mode and exploration_owner is None:
            self._handle_command({
                'type': 'cancel_navigation', 'requestId': 'drive-mode',
            }, Future())
        result = handle.get_result_async()
        result.add_done_callback(
            lambda response: self._on_nav_result(response, exploration_owner)
        )

    def _on_cancel_response(
        self,
        future: Any,
        completion: Future[dict[str, Any]],
    ) -> None:
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        with self._lock:
            response = self._navigation.cancel_response(accepted)
        if not completion.done():
            completion.set_result(response)

    def _on_nav_feedback(self, feedback_message: Any) -> None:
        remaining = float(feedback_message.feedback.distance_remaining)
        with self._lock:
            try:
                self._navigation.feedback(remaining)
            except ValueError:
                return

    def _on_nav_result(
        self,
        future: Any,
        exploration_owner: tuple[int, str] | None = None,
    ) -> None:
        try:
            status = future.result().status
        except Exception:
            status = GoalStatus.STATUS_ABORTED
        state = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(status, 'failed')
        with self._lock:
            self._navigation.finish(state)
            self._goal_handle = None
        if exploration_owner is not None:
            session_id, request_id = exploration_owner
            if self._exploration.session_id == session_id:
                self._exploration.goal_result(
                    request_id,
                    outcome=state,
                    now=time.monotonic(),
                    map_receipt=self._map_receipt,
                )
            self._exploration_cancel_future = None
            self._exploration_cancel_retry_at = -math.inf

    def _health_tick(self) -> None:
        if self._controllers.service_is_ready() and (
            self._controller_request is None or self._controller_request.done()
        ):
            self._controller_request = self._controllers.call_async(ListControllers.Request())
            self._controller_request.add_done_callback(self._on_controllers)
        if self._amcl_state.service_is_ready() and (
            self._amcl_request is None or self._amcl_request.done()
        ):
            self._amcl_request = self._amcl_state.call_async(GetState.Request())
            self._amcl_request.add_done_callback(self._on_amcl_state)
        if not self._explore_enabled:
            return
        now = time.monotonic()
        for name, client in self._nav2_lifecycle_clients.items():
            pending = self._nav2_lifecycle_pending.get(name)
            if pending is not None and pending.done():
                try:
                    active = pending.result().current_state.id == 3
                except Exception:
                    active = False
                self._nav2_lifecycle_states[name] = active
                self._nav2_lifecycle_updated_at[name] = now
                self._nav2_lifecycle_pending.pop(name, None)
                self._nav2_lifecycle_requested_at.pop(name, None)
                pending = None
            if pending is not None:
                if now - self._nav2_lifecycle_requested_at[name] > 1.0:
                    pending.cancel()
                    self._nav2_lifecycle_pending.pop(name, None)
                    self._nav2_lifecycle_requested_at.pop(name, None)
                    self._nav2_lifecycle_states[name] = False
                    self._nav2_lifecycle_updated_at[name] = now
                continue
            if not client.service_is_ready():
                self._nav2_lifecycle_states[name] = False
                self._nav2_lifecycle_updated_at[name] = now
                continue
            try:
                self._nav2_lifecycle_pending[name] = client.call_async(GetState.Request())
                self._nav2_lifecycle_requested_at[name] = now
            except Exception as exc:
                self._nav2_lifecycle_states[name] = False
                self._nav2_lifecycle_updated_at[name] = now
                self.get_logger().warning(f'Cannot query Nav2 lifecycle state for {name}: {exc}')

    def _on_controllers(self, future: Any) -> None:
        try:
            controllers = future.result().controller
            active = any(
                controller.name == 'mecanum_drive_controller' and controller.state == 'active'
                for controller in controllers
            )
        except Exception:
            active = False
        with self._lock:
            self._controller_active = active
            if active:
                self._last_seen['controller'] = time.monotonic()
            else:
                self._last_seen.pop('controller', None)

    def _on_amcl_state(self, future: Any) -> None:
        try:
            active = future.result().current_state.id == 3
        except Exception:
            active = False
        with self._lock:
            self._localization_active = active

    def _extra_messages(self) -> list[dict[str, Any]]:
        with self._lock:
            messages = []
            if self._lidar_link is not None and self._lidar_state is not None:
                messages.append({'type': 'lidar_motor', 'payload': dict(self._lidar_state)})
            if self._mode == 'robot':
                now = time.monotonic()
                messages.append(self._hardware_status.message(now))
                drive_state = self._drive_state.message(now)
                if drive_state['payload'] is not None:
                    drive_state['payload']['drive_mode'] = self.drive_mode
                messages.append(drive_state)
        if getattr(self, '_explore_enabled', False):
            now = time.monotonic()
            ready_error = self._exploration_readiness_error(now, for_start=True)
            current_goal = self._exploration.current_viewpoint
            grid = self._exploration_grid()
            free_area = (
                sum(value == 0 for value in grid.cells) * grid.resolution**2
                if grid is not None else None
            )
            payload = self._exploration.snapshot(
                can_start=(self._exploration.can_start and ready_error is None),
            )
            payload.update({
                'canPause': self._exploration.state == 'running',
                'canResume': (
                    self._exploration.state == 'paused' and ready_error is None
                ),
                'currentGoal': (
                    {'x': current_goal.x, 'y': current_goal.y, 'yaw': current_goal.yaw}
                    if current_goal is not None else None
                ),
                'discoveredAreaM2': round(free_area, 3) if free_area is not None else None,
                'elapsedSeconds': (
                    max(0.0, now - self._exploration.started_at)
                    if self._exploration.started_at is not None else 0.0
                ),
                'remainingReachableFrontiers': getattr(
                    self, '_exploration_remaining_frontiers', None,
                ),
                'mapSaveStatus': getattr(
                    self, '_exploration_map_save_status', 'not_requested',
                ),
                'mapSaveMessage': getattr(self, '_exploration_map_save_message', None),
                'returnHomeStatus': getattr(
                    self, '_exploration_return_home_status', 'not_requested',
                ),
                'returnHomeMessage': getattr(
                    self, '_exploration_return_home_message', None,
                ),
            })
            messages.append({
                'version': 1,
                'type': 'exploration_state',
                'payload': payload,
            })
        return messages

    def _should_poll_lidar(self) -> bool:
        if self._web.has_clients:
            return True
        now = time.monotonic()
        with self._lock:
            # Bridge the five-second L1 delay plus ROS publication latency.
            return self._drive_state.armed(now) and (
                now - self._last_operator_at <= 6.0 or self._drive_state.returning_home(now)
            )

    def _lidar_worker(self) -> None:
        """Run radar HTTP off the ROS and web threads."""
        assert self._lidar_link is not None
        while not self._lidar_stop.is_set():
            with self._lock:
                requests = list(self._lidar_requests)
                self._lidar_requests.clear()
            for action, completion in requests:
                error = self._lidar_link.command(action)
                if not completion.done():
                    completion.set_result({'error': error} if error else {})
            if self._should_poll_lidar():
                state = self._lidar_link.state()
            else:
                state = None
            with self._lock:
                self._lidar_state = state
            self._lidar_wake.wait(timeout=1.0)
            self._lidar_wake.clear()

    def destroy_node(self) -> bool:
        self._lidar_stop.set()
        self._lidar_wake.set()
        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._web.stop()
        self._navigate.destroy()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: DashboardGateway | None = None
    try:
        node = DashboardGateway()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
