"""ROS 2 node backing the local mecanum robot dashboard."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future
import copy
import json
import math
import secrets
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock as SteadyClock, ClockType
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vehicle_operator_interfaces.srv import ClaimOperator, OperatorCommand
from vehicle_operator_interfaces.srv import ReleaseOperator, RenewOperator, UsbLidarCommand

from .drive_state import DriveStateCache
from .frames import apply_ros_transform_2d, occupancy_grid_payload
from .frames import transform_to_pose_2d
from .hardware_status import HardwareStatusCache
from .mission_manager import MissionManager
from .lidar_motor import LidarMotorLink
from .nav_diagnostics import NavDiagnosticSink
from .navigation import NavigationLifecycle
from .operator_session import OperatorSession
from .safety import DASHBOARD_CMD_TOPIC, ROBOT_ROS_MAX_AGE, RosFreshnessGate
from .safety import lidar_motor_stop_error, unlinked_drive_is_stationary
from .safety import TeleopSafety, TeleopWatchdog
from .safety import TransformStampTracker
from .security import load_json_object
from .transforms import try_laser_scan_to_points
from .usb_lidar import (
    UsbLidarOperation,
    bridge_event_is_fresh,
    validate_usb_lidar_event,
)
from vehicle_robot_link.navigation_readiness import NAV2_LIFECYCLE_MAX_AGE_SECONDS, SINGLE_GOAL_NODES

from .protocol import ProtocolError, validate_command


MAP_MAX_AGE_S = 3.0
SCAN_MAX_AGE_S = 1.5
MAP_FUTURE_TOLERANCE_NS = 100_000_000
RUNTIME_MODE_STOP_TIMEOUT_S = 5.0
RUNTIME_MODE_DISARM_TIMEOUT_S = 3.0


class DashboardGateway(Node):
    def __init__(self) -> None:
        super().__init__('vehicle_dashboard_gateway')
        self.declare_parameter('robot_mode', 'simulation')
        self.declare_parameter('transport', 'wifi')
        self.declare_parameter('observe_only', False)
        self.declare_parameter('max_lidar_points', 360)
        self.declare_parameter('lidar_radar_url', '')
        self.declare_parameter('lidar_radar_token', '')
        self.declare_parameter('operator_lease_timeout', 1.0)

        mode = str(self.get_parameter('robot_mode').value)
        if mode not in {'simulation', 'robot'}:
            raise ValueError("robot_mode must be 'simulation' or 'robot'")
        self._mode = mode
        self._transport = str(self.get_parameter('transport').value)
        self._observe_only = (self._transport == 'usb_only'
                              and self.get_parameter('observe_only').value)
        if self._transport not in {'wifi', 'usb_only'}:
            raise ValueError("transport must be 'wifi' or 'usb_only'")
        self._operator_sessions = OperatorSession(
            float(self.get_parameter('operator_lease_timeout').value)
        )
        self._operator_release_queued = False
        self._operator_release_completion: Future[dict[str, Any]] | None = None
        self._operator_release_command_started = False
        self._operator_release_disarm: Any = None
        self._drive_control_pending = False
        self._operator_release_disarm_ok: bool | None = None
        self._operator_release_started_at = -math.inf
        self._operator_release_retry_at = -math.inf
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
        self._last_scan_rejection: str | None = 'no valid LiDAR scan received'
        self._usb_lidar_lock = threading.Lock()
        self._usb_lidar_client = None
        self._usb_lidar_state: dict[str, Any] | None = None
        self._usb_lidar_status_received_at = -math.inf
        self._usb_lidar_last_result: dict[str, Any] | None = None
        self._usb_lidar_operations: dict[str, tuple[UsbLidarOperation, Future]] = {}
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
        self._map_base_stamp = TransformStampTracker()
        self._sim_tf_observation: tuple[float, str] | None = None
        self._navigation = NavigationLifecycle()
        self._mission = MissionManager()
        self._mission_cancel_future: Any = None
        self._mission_cancel_retry_at = -math.inf
        self._mission_cancel_pending = False
        self._source_switch: dict[str, Any] | None = None
        self._last_source_switch_result = {'status': 'unavailable', 'reason': ''}
        self._goal_handle: Any = None
        self._current_nav_attempt: dict[str, Any] | None = None
        self._nav_diagnostics: list[tuple[dict[str, Any], dict[str, Any]]] = []
        self._motion_pending: set[Any] = set()
        self._mode_canceled_goals: set[Any] = set()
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
        self._operator_state_publisher = self.create_publisher(
            String, '/robot/operator/state', map_qos,
        )
        self._operator_reply_publisher = self.create_publisher(
            String, '/robot/operator/replies', 10,
        )
        self.create_service(
            ClaimOperator, '/robot/operator/claim', self._on_operator_claim,
        )
        self.create_service(
            RenewOperator, '/robot/operator/renew', self._on_operator_renew,
        )
        self.create_service(
            ReleaseOperator, '/robot/operator/release', self._on_operator_release,
        )
        self.create_service(
            OperatorCommand, '/robot/operator/command', self._on_operator_command,
        )
        self.create_timer(0.2, self._operator_api_tick)
        tf_static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self._scan_callback_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data,
            callback_group=self._scan_callback_group,
        )
        self.create_subscription(
            CollisionMonitorState, '/collision_monitor_state',
            self._on_collision_monitor_state, 10,
        )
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
        self._controller_request: Any = None
        servers = SINGLE_GOAL_NODES
        self._supervisor_lifecycle_nodes: tuple[str, ...] = ()
        self._supervisor_lifecycle: tuple[float, dict[str, tuple[bool, float | None]]] | None = None
        self._supervisor_start: tuple[float, str, bool] | None = None
        if self._mode == 'robot':
            servers = ()
            self._supervisor_lifecycle_nodes = tuple(SINGLE_GOAL_NODES)
            self.create_subscription(
                String, '/robot/navigation/lifecycle_readiness',
                self._on_supervisor_lifecycle_readiness, 1,
            )
        self._nav2_lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in servers
        }
        self._nav2_lifecycle_pending: dict[str, Any] = {}
        self._nav2_lifecycle_requested_at: dict[str, float] = {}
        self._nav2_lifecycle_states: dict[str, bool] = {}
        self._nav2_lifecycle_updated_at: dict[str, float] = {}
        self._navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        if self._mode == 'robot':
            self._drive_state = DriveStateCache()
            self.create_subscription(String, '/robot/drive_state', self._on_drive_state, 1)
            self._drive_control = self.create_client(SetBool, '/robot/drive/set_armed')
            self._drive_source_control = self.create_client(
                SetBool, '/robot/drive/set_control_source',
            )
            self._navigation_stop = self.create_client(Trigger, '/robot/navigation/stop')
            self._last_operator_at = -math.inf
            self._operator_publisher = self.create_publisher(Bool, '/robot/operator_present', 1)
            self.create_timer(0.2, self._publish_operator_presence)
            self._hardware_status = HardwareStatusCache()
            self.create_subscription(String, '/robot/hardware_status', self._on_hardware_status, 1)
            if self._transport == 'usb_only':
                self._usb_lidar_client = self.create_client(
                    UsbLidarCommand, '/robot/usb/lidar_command',
                )
                self.create_subscription(
                    String, '/robot/usb/lidar_status', self._on_usb_lidar_status, 10,
                )


        self.create_timer(0.05, self._control_tick)
        self.create_timer(
            0.1, self._mission_tick,
            clock=SteadyClock(clock_type=ClockType.STEADY_TIME),
        )
        self.create_timer(
            0.1, self._transform_tick,
            clock=SteadyClock(clock_type=ClockType.STEADY_TIME),
        )
        self.create_timer(
            0.25, self._health_tick, clock=SteadyClock(clock_type=ClockType.STEADY_TIME),
        )

        # LiDAR motor control is a real-robot feature only; Gazebo has none.
        radar_url = str(self.get_parameter('lidar_radar_url').value)
        self._lidar_link: LidarMotorLink | None = None
        self._lidar_state: dict[str, Any] | None = None
        self._lidar_requests: deque[tuple[str, Future[dict[str, Any]]]] = deque()
        self._lidar_wake = threading.Event()
        self._lidar_stop = threading.Event()
        if self._mode == 'robot' and self._transport != 'usb_only' and radar_url:
            self._lidar_link = LidarMotorLink(
                radar_url, str(self.get_parameter('lidar_radar_token').value)
            )

        if self._lidar_link is not None:
            threading.Thread(target=self._lidar_worker, daemon=True).start()
        self._start_nav_diagnostic_sink()

    def _start_nav_diagnostic_sink(self) -> None:
        self._nav_diagnostic_sink = NavDiagnosticSink(self.get_logger().warning)

    def _claim_operator(self, client_id: str) -> dict[str, object]:
        return self._operator_sessions.claim(client_id)

    def _renew_operator(self, client_id: str, lease_id: str) -> bool:
        return self._operator_sessions.renew(client_id, lease_id)

    def _begin_operator_release(
        self, client_id: str, lease_id: str,
    ) -> Future[dict[str, Any]] | None:
        if not self._operator_sessions.begin_release(client_id, lease_id):
            return None
        return self._queue_operator_release()

    def _submit_operator_command(
        self,
        command: dict[str, Any],
        client_id: str,
        lease_id: str,
    ) -> tuple[bool, str, Future[dict[str, Any]] | None]:
        if not self._operator_sessions.authorize(client_id, lease_id):
            return False, 'operator lease is missing, expired, or replaced', None
        if command['type'] not in {
            'set_drive_mode', 'drive_arm', 'drive_disarm', 'lidar_motor',
            'soft_stop', 'cancel_navigation', 'teleop_heartbeat', 'navigate_goal', 'set_control_source',
        }:
            return False, 'command is not supported by the live Nav Goal profile', None
        if getattr(self, '_observe_only', False) and command['type'] in {
            'set_drive_mode', 'drive_arm', 'navigate_goal', 'set_control_source', 'teleop_heartbeat',
        }:
            return False, 'observe-only USB session', None
        if not self._operator_sessions.renew(client_id, lease_id):
            return False, 'operator lease expired', None
        if command['type'] == 'set_control_source':
            if command.get('source') not in {'rviz', 'ps4'}:
                return False, 'invalid control source', None
            command = dict(command, _source_operator=(client_id, lease_id))
        return True, '', self.dispatch(command)

    def _on_operator_claim(self, request, response):
        result = self._claim_operator(request.client_id)
        response.granted = bool(result['granted'])
        response.lease_id = str(result['lease_id'])
        response.reason = str(result['reason'])
        return response

    def _on_operator_renew(self, request, response):
        renewed = self._renew_operator(request.client_id, request.lease_id)
        response.renewed = renewed
        response.reason = '' if renewed else 'operator lease is missing, expired, or replaced'
        return response

    def _on_operator_release(self, request, response):
        if self._begin_operator_release(request.client_id, request.lease_id) is None:
            response.accepted = False
            response.reason = 'operator lease is missing, expired, replaced, or already releasing'
            return response
        response.accepted = True
        response.reason = 'handoff started; control remains blocked until stop, cancel, and disarm settle'
        return response

    def _on_operator_command(self, request, response):
        try:
            command = validate_command(load_json_object(request.command_json))
        except (ProtocolError, ValueError, TypeError, OverflowError, RecursionError) as error:
            response.accepted = False
            response.reason = str(error)
            return response
        if command['type'] in {'claim_operator', 'release_operator'}:
            response.accepted = False
            response.reason = 'use the dedicated operator lease service'
            return response
        accepted, reason, queued = self._submit_operator_command(
            command, request.client_id, request.lease_id,
        )
        if not accepted or queued is None:
            response.accepted = False
            response.reason = reason
            return response
        request_id = command['requestId']
        queued.add_done_callback(
            lambda result: self._publish_operator_reply(request.client_id, request_id, result)
        )
        response.accepted = True
        response.reason = ''
        return response

    def _publish_operator_reply(self, client_id: str, request_id: str, future) -> None:
        try:
            result = future.result()
            payload = {
                'client_id': client_id,
                'requestId': request_id,
                'ok': not bool(result.get('error')),
                'result': result,
            }
        except Exception as error:
            payload = {
                'client_id': client_id,
                'requestId': request_id,
                'ok': False,
                'result': {'error': str(error)},
            }
        message = String()
        message.data = json.dumps({
            'version': 1,
            'type': 'operator_reply',
            'payload': payload,
        }, separators=(',', ':'))
        self._operator_reply_publisher.publish(message)

    def _queue_operator_release(self) -> Future[dict[str, Any]]:
        with self._lock:
            if self._operator_release_queued and self._operator_release_completion is not None:
                return self._operator_release_completion
            self._operator_release_queued = True
            self._operator_release_command_started = False
            completion = Future()
            self._operator_release_completion = completion
            self._commands.append(({
                'type': '_operator_release',
                'requestId': f'operator-release-{secrets.token_hex(8)}',
            }, completion))
        stop_usb_lidar = getattr(self, '_stop_usb_lidar_for_release', None)
        if callable(stop_usb_lidar):
            stop_usb_lidar()
        return completion

    def _stop_usb_lidar_for_release(self) -> None:
        """Clear a pending UI intent and request a bounded sensor STOP on lease loss."""
        self._clear_usb_lidar_intent(
            'operator lease was released or expired', 'operator-release-lidar',
        )

    def _clear_usb_lidar_intent(self, reason: str, request_prefix: str) -> None:
        """Invalidate pending USB sensor work before a control ownership handoff."""
        if self._transport != 'usb_only':
            return
        with self._usb_lidar_lock:
            pending = list(self._usb_lidar_operations.values())
            self._usb_lidar_operations.clear()
        for operation, completion in pending:
            result = operation.cancel(reason)
            if not completion.done():
                completion.set_result({'error': result['error']})
        self._request_usb_lidar_stop(request_prefix)

    def _request_usb_lidar_stop(self, request_prefix: str) -> None:
        """Queue one unconditional LiDAR STOP without waiting on the ROS executor."""
        client = self._usb_lidar_client
        if client is None or not client.service_is_ready():
            return
        with self._usb_lidar_lock:
            state = self._usb_lidar_state
        request = UsbLidarCommand.Request()
        request.request_id = f'{request_prefix}-{secrets.token_hex(8)}'
        request.action = 'stop'
        request.generation = (
            state.get('generation', 0)
            if isinstance(state, dict) and type(state.get('generation')) is int else 0
        )
        try:
            future = client.call_async(request)
        except Exception as error:
            self.get_logger().warning(f'USB LiDAR safety STOP could not be queued: {error}')
            return

        def report_stop_failure(done) -> None:
            try:
                response = done.result()
                if not response.accepted:
                    self.get_logger().warning(
                        f'USB LiDAR safety STOP was rejected: {response.reason}'
                    )
            except Exception as error:  # DDS/service loss remains a visible, fail-closed failure.
                self.get_logger().warning(f'USB LiDAR safety STOP failed: {error}')

        future.add_done_callback(report_stop_failure)

    def _operator_api_tick(self) -> None:
        now = time.monotonic()
        expired_owner = self._operator_sessions.expire(now=now)
        state = self._operator_sessions.state(now=now)
        if expired_owner is not None or (
            state['handoff_pending']
            and self._operator_release_completion is None
            and now >= self._operator_release_retry_at
        ):
            self._queue_operator_release()
        self._advance_operator_release(now)

        payload = self.snapshot()
        payload.pop('map', None)
        message = String()
        message.data = json.dumps({
            'version': 1,
            'type': 'operator_state',
            'payload': payload,
        }, separators=(',', ':'))
        self._operator_state_publisher.publish(message)

    def _advance_operator_release(self, now: float) -> None:
        completion = self._operator_release_completion
        if (
            completion is None
            or completion.done()
            or not self._operator_release_command_started
        ):
            return
        disarmed = self._mode != 'robot'
        if not disarmed:
            drive = self._drive_state.message(now)['payload']
            hardware = self._hardware_status.message(now)['payload']
            disarmed = unlinked_drive_is_stationary(drive, hardware)
        if not disarmed:
            if self._operator_release_disarm_ok is None:
                if self._operator_release_disarm is None:
                    if now < self._operator_release_retry_at:
                        return
                    if not self._drive_control.service_is_ready():
                        self._operator_release_retry_at = now + 1.0
                        return
                    self._operator_release_disarm = self._drive_control.call_async(
                        SetBool.Request(data=False)
                    )
                    self._operator_release_started_at = now
                    return
                if not self._operator_release_disarm.done():
                    if now - self._operator_release_started_at <= 2.0:
                        return
                    self._operator_release_disarm.cancel()
                    self._operator_release_disarm = None
                    self._operator_release_retry_at = now + 1.0
                    return
                try:
                    self._operator_release_disarm_ok = bool(
                        self._operator_release_disarm.result().success
                    )
                except Exception:
                    self._operator_release_disarm_ok = False
                self._operator_release_disarm = None
                if not self._operator_release_disarm_ok:
                    self._operator_sessions.complete_release(safe=False)
                    completion.set_result({'error': 'drive disarm did not complete'})
                    self._finish_operator_release(now)
                    return
            disarmed = (
                self._operator_release_disarm_ok
                and drive is not None
                and drive['linked']
                and not drive['armed']
                and not drive['motion_enabled']
                and drive['ps4_active'] is False
            )

        navigation_settled = (
            not self._stop_needed
            and self._navigation.state not in {'pending', 'active', 'canceling'}
            and self._goal_handle is None
            and not self._motion_pending
        )
        if disarmed and navigation_settled:
            self._operator_sessions.complete_release(safe=True)
            completion.set_result({})
            self._finish_operator_release(now)

    def _finish_operator_release(self, now: float) -> None:
        self._operator_release_retry_at = now + 1.0
        self._operator_release_queued = False
        self._operator_release_completion = None
        self._operator_release_command_started = False
        self._operator_release_disarm = None
        self._operator_release_disarm_ok = None

    def _seen(self, source: str) -> None:
        with self._lock:
            self._last_seen[source] = time.monotonic()

    def _on_hardware_status(self, message: String) -> None:
        with self._lock:
            self._hardware_status.update(message.data, time.monotonic())

    def _on_drive_state(self, message: String) -> None:
        replaced = False
        proximity_stop = False
        with self._lock:
            now = time.monotonic()
            if self._drive_state.update(message.data, now):
                sample = self._drive_state.message(now)['payload']
                replaced = (self._drive_boot_id is not None
                            and self._drive_boot_id != sample['boot_id'])
                self._drive_boot_id = sample['boot_id']
                proximity_stop = sample.get('stop_reason') == 'proximity_stop'
                if self._drive_state.linked:
                    self._last_seen['drive_state'] = now
                else:
                    self._last_seen.pop('drive_state', None)
        if proximity_stop:
            self._record_nav_diagnostic(
                'esp32_proximity_stop', detail='stop_reason=proximity_stop',
            )
            self._mission_safety_fault('hardware_fault', 'ESP32 proximity STOP')
        if replaced:
            self._record_nav_diagnostic('drive_boot_replaced')
            self._change_drive_mode('manual')
        self._reset_drive_mode_if_needed(now)

    def _reset_drive_mode_if_needed(self, now: float) -> None:
        if self._mode != 'robot' or self.drive_mode != 'auto':
            return
        sample = self._drive_state.message(now)['payload']
        with self._lock:
            freshness = dict(self._last_seen)
        reason = None
        detail = None
        if sample is None:
            reason, detail = 'drive_feedback_unavailable', 'drive state is missing or invalid'
        elif not sample['linked']:
            reason, detail = 'drive_link_lost', 'linked=false'
        elif not sample['armed']:
            reason, detail = 'drive_disarmed', f"stop_reason={sample.get('stop_reason')}"
        elif sample['stop_reason'] == 'session_replaced':
            reason, detail = 'drive_session_replaced', 'stop_reason=session_replaced'
        elif not self._teleop.gate.is_fresh('scan', now, freshness):
            reason, detail = 'stale_scan', 'LiDAR scan is stale'
        if reason is not None:
            self._record_nav_diagnostic(reason, detail)
            self._change_drive_mode('manual')

    def _change_drive_mode(self, mode: str, *, cancel_operator_only: bool = False) -> None:
        if mode == 'manual':
            self._invalidate_mission('mode_change', terminal_state='canceled')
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
                self._mode_canceled_goals.update(self._motion_pending)
                if self._goal_handle is not None:
                    self._handle_command({
                        'type': 'cancel_navigation', 'requestId': 'drive-mode',
                    }, Future())

    def _publish_operator_presence(self) -> None:
        present = self._operator_present()
        if present:
            with self._lock:
                self._last_operator_at = time.monotonic()
        elif self.drive_mode == 'auto':
            # Without a live lease, cancel Auto and revoke motion authority.
            self._record_nav_diagnostic('operator_presence_lost')
            self._invalidate_mission('session_loss', terminal_state='fault')
            self._change_drive_mode('manual', cancel_operator_only=True)
        self._operator_publisher.publish(Bool(data=present))

    def _operator_present(self, now: float | None = None) -> bool:
        sessions = getattr(self, '_operator_sessions', None)
        if sessions is not None:
            state = sessions.state(now=now)
            return bool(state['owner_present'])
        return False

    def _on_map(self, message: OccupancyGrid) -> None:
        stamp_ns = (
            message.header.stamp.sec * 1_000_000_000
            + message.header.stamp.nanosec
        )
        now_ros = self.get_clock().now().nanoseconds
        stamp_age_ns = now_ros - stamp_ns
        if (
            stamp_ns <= 0
            or stamp_age_ns < -MAP_FUTURE_TOLERANCE_NS
            or stamp_age_ns > MAP_MAX_AGE_S * 1_000_000_000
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

    def _on_scan(self, message: LaserScan) -> None:
        now_ros = self.get_clock().now().nanoseconds
        stamp_ns = (
            message.header.stamp.sec * 1_000_000_000
            + message.header.stamp.nanosec
        )
        stamp_age_ns = now_ros - stamp_ns
        frame_id = message.header.frame_id.lstrip('/')
        if frame_id != 'lidar_link':
            self._discard_scan(
                f'unexpected frame_id {message.header.frame_id!r}'
            )
            return
        if (
            not math.isfinite(message.scan_time)
            or message.scan_time <= 0.0
        ):
            self._discard_scan(f'invalid scan_time {message.scan_time!r}')
            return
        if (
            not math.isfinite(message.time_increment)
            or message.time_increment < 0.0
        ):
            self._discard_scan(
                f'invalid time_increment {message.time_increment!r}'
            )
            return
        if stamp_age_ns < -100_000_000:
            self._discard_scan(
                'scan timestamp is more than 100 ms in the future'
            )
            return
        if stamp_age_ns > 1_500_000_000:
            self._discard_scan('scan timestamp is more than 1.5 s old')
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
            self._discard_scan('scan contains no usable range points')
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                message.header.frame_id.lstrip('/'),
                Time.from_msg(message.header.stamp),
                timeout=Duration(seconds=1.0),
            )
            map_points = apply_ros_transform_2d(points, transform)
        except (TransformException, TypeError, ValueError) as exc:
            detail = f'{type(exc).__name__}: {exc}'
            self._discard_scan(
                'map-to-LiDAR TF lookup failed: ' + detail[:160]
            )
            return
        with self._lock:
            self._lidar = map_points
            self._last_seen['scan'] = time.monotonic()
            self._last_scan_rejection = None

    def _discard_scan(self, reason: str = 'invalid or stale scan') -> None:
        """Clear stale map points and remove LiDAR from the freshness gate."""
        with self._lock:
            self._lidar = []
            self._last_seen.pop('scan', None)
            self._last_scan_rejection = reason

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
        except (TransformException, TypeError, ValueError) as exc:
            if getattr(self, '_mode', None) == 'simulation':
                self._sim_tf_observation = (time.monotonic(), f'{type(exc).__name__}: {exc}')
            return
        with self._lock:
            self._pose = pose
            stamp_changed = self._map_base_stamp.observe(
                transform.header.stamp.sec,
                transform.header.stamp.nanosec,
            )
            if stamp_changed:
                self._last_seen['map_to_base'] = time.monotonic()
            if getattr(self, '_mode', None) == 'simulation':
                self._sim_tf_observation = (
                    time.monotonic(), 'fresh stamp' if stamp_changed else 'repeated stamp',
                )
    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        blocker, execution_ready = self._start_readiness(now) if self._mode == 'robot' else ('', True)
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
            scan_age = max(0.0, now - freshness['scan']) if 'scan' in freshness else None
            odometry_age = max(0.0, now - freshness['odom']) if 'odom' in freshness else None
            transport = getattr(self, '_transport', 'wifi')
            lidar_status = (
                self._usb_lidar_snapshot(now, scan_age)
                if self._mode == 'robot' and transport == 'usb_only'
                else copy.deepcopy(getattr(self, '_lidar_state', None))
            )
            payload = {
                'mode': self._mode,
                'transport': transport,
                'observe_only': getattr(self, '_observe_only', False),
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
                'drive_status': (
                    self._drive_state.message(now)['payload']
                    if self._mode == 'robot' and hasattr(self, '_drive_state') else None
                ),
                'hardware_status': (
                    self._hardware_status.message(now)['payload']
                    if self._mode == 'robot' and hasattr(self, '_hardware_status') else None
                ),
                'lidar_status': lidar_status,
                'health': {
                    'ros': teleop_ready,
                    'controller': (
                        self._teleop.gate.is_fresh('drive_state', now, freshness)
                        if self._mode == 'robot' else self._controller_active
                    ),
                    'odometry': odometry_fresh,
                    'lidar': now - freshness.get('scan', -math.inf) <= 1.5,
                    'scan_age_s': scan_age,
                    'odometry_age_s': odometry_age,
                    'localization': pose_fresh,
                    'nav2_unready': self._nav2_lifecycle_unready(now),
                    'start_blocker': blocker,
                    'execution_ready': execution_ready,
                },
                'navigation': self._navigation.snapshot(),
                'mission': self._mission.snapshot(),
                'operator': self._operator_sessions.state(now=now),
                'control_source': self._control_source_snapshot(now),
            }
        return payload

    def _usb_lidar_snapshot(
        self, now: float, scan_age_s: float | None,
    ) -> dict[str, Any]:
        with self._usb_lidar_lock:
            event = copy.deepcopy(self._usb_lidar_state)
            received_at = self._usb_lidar_status_received_at
            last_result = copy.deepcopy(self._usb_lidar_last_result)
            pending = list(self._usb_lidar_operations.items())
        age = now - received_at
        fresh = event is not None and 0.0 <= age <= 0.25
        flags = event['flags'] if fresh else 0
        pending_id = pending[0][0] if pending else ''
        request_id = (event.get('request_id') or pending_id) if fresh else pending_id
        operation = pending[0][1][0] if pending else None
        phase = (
            last_result.get('phase')
            if last_result is not None and last_result.get('request_id') == request_id
            else ('accepted' if operation is not None and operation.service_accepted else None)
        )
        return {
            'available': bool(fresh and flags & 0x01),
            'status': event['motor_state'] if fresh else 'unavailable',
            'owner': event['owner'] if fresh else 'unavailable',
            'generation': event['generation'] if fresh else None,
            'request_id': request_id,
            'phase': phase,
            'pending': bool(pending),
            'accepted_by_bridge': bool(
                operation.service_accepted if operation is not None
                else last_result and last_result.get('request_id') == request_id
            ),
            'sent_to_device': bool(
                last_result and last_result.get('request_id') == request_id
                and last_result.get('phase') in {'received', 'queued', 'acknowledged'}
            ),
            'acknowledged': bool(
                last_result and last_result.get('request_id') == request_id
                and last_result.get('phase') == 'acknowledged'
                and last_result.get('accepted') is True
            ),
            'streaming': bool(flags & 0x04),
            'hardware_ready': bool(flags & 0x02),
            'feedback_fresh': bool(flags & 0x20 and fresh),
            'pwm_ready': bool(flags & 0x08),
            'pwm_fault': bool(flags & 0x10),
            'target_hz': event['target_millihz'] / 1000.0 if fresh else None,
            'speed_hz': event['speed_millihz'] / 1000.0 if fresh else None,
            'age_s': age if fresh else None,
            'scan_age_s': scan_age_s,
            'reason_code': event['reason_code'] if fresh else None,
            'reason': (
                last_result.get('reason', '') if phase in {'timeout', 'superseded'}
                or (last_result and last_result.get('accepted') is False)
                else ''
            ),
        }

    def _control_source_snapshot(self, now: float) -> dict[str, Any]:
        drive = (
            self._drive_state.message(now)['payload']
            if self._mode == 'robot' and hasattr(self, '_drive_state') else None
        )
        actual = drive.get('control_source', 'unavailable') if drive is not None else 'unavailable'
        transition = getattr(self, '_source_switch', None)
        result = getattr(self, '_last_source_switch_result', {'status': 'unavailable', 'reason': ''})
        status = 'pending' if transition is not None else (
            result['status'] if result['status'] == 'rejected'
            else 'confirmed' if actual != 'unavailable' else 'unavailable'
        )
        return {
            'selected': transition['target'] if transition is not None else actual,
            'actual': actual,
            'status': status,
            'reason': transition.get('reason', '') if transition is not None else result['reason'],
            'ps4_receiver_available': (
                drive.get('ps4_receiver_ready') if drive is not None else None
            ),
            'ps4_connected': drive.get('ps4_connected') if drive is not None else None,
            'ps4_active': drive.get('ps4_active') if drive is not None else None,
        }

    def _begin_control_source_switch(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        if self._mode != 'robot':
            return {'error': 'control source selection is available only on the real robot'}
        if getattr(self, '_source_switch', None) is not None:
            return {'error': 'a control source switch is already pending'}
        now = time.monotonic()
        drive = self._drive_state.message(now)['payload']
        if drive is None or not drive['linked']:
            return {'error': 'a fresh linked firmware status is required to switch control source'}
        if any(type(drive.get(name)) is not bool for name in (
            'ps4_receiver_ready', 'ps4_connected', 'ps4_active',
        )):
            return {'error': 'fresh firmware PS4 receiver and connection status is required'}
        binding = command.get('_source_operator')
        if binding is not None and not self._operator_sessions.authorize(*binding):
            return {'error': 'operator lease lost before control switch'}
        target_ready = command['source'] != 'ps4' or (
            drive['ps4_receiver_ready'] and drive['ps4_connected']
        )
        if target_ready and drive['control_source'] == command['source'] and not (
            drive.get('armed') or drive.get('motion_enabled') or drive['ps4_active']
        ) and not self._stop_needed and self._goal_handle is None and not self._motion_pending \
                and self._navigation.state not in {'pending', 'active', 'canceling'}:
            self._last_source_switch_result = {'status': 'confirmed', 'reason': ''}
            return {}

        if getattr(self, '_transport', 'wifi') == 'usb_only':
            clear_lidar_intent = getattr(self, '_clear_usb_lidar_intent', None)
            if callable(clear_lidar_intent):
                clear_lidar_intent(
                    'control source changed while USB LiDAR request was pending',
                    'source-handoff-lidar-stop',
                )

        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._stop_robot_motion()
        self._invalidate_mission('cancel', terminal_state='canceled')
        if self.drive_mode != 'manual':
            self._change_drive_mode('manual')
        self._source_switch = {
            'target': command['source'],
            'operator_binding': binding,
            'completion': completion,
            'stage': 'request_disarm',
            'deadline': now + 3.0,
            'disarm_requested_at': None,
            'source_requested_at': None,
            'service_future': None,
            'reason': '',
        }
        self._last_source_switch_result = {'status': 'pending', 'reason': ''}
        return None

    def _finish_control_source_switch(self, result: dict[str, Any]) -> None:
        transition = self._source_switch
        if transition is None:
            return
        self._source_switch = None
        self._last_source_switch_result = {
            'status': 'rejected' if 'error' in result else 'confirmed',
            'reason': result.get('error', ''),
        }
        completion = transition['completion']
        if not completion.done():
            completion.set_result(result)

    def _supervise_control_source_switch(self) -> None:
        transition = getattr(self, '_source_switch', None)
        if transition is None:
            return
        now = time.monotonic()
        binding = transition.get('operator_binding')
        if binding is not None and not self._operator_sessions.authorize(*binding):
            self._finish_control_source_switch({'error': 'operator lease lost during switch'})
            return
        if now >= transition['deadline']:
            drive = self._drive_state.message(now)['payload']
            if transition['stage'] == 'awaiting_stop' and drive is not None and drive.get('ps4_active'):
                reason = 'PS4 input is active; release the controls and retry the source switch'
            elif transition['stage'] == 'awaiting_stop':
                reason = 'firmware did not confirm stopped and disarmed before the source switch'
            else:
                reason = 'firmware did not confirm the requested control source before timeout'
            self._finish_control_source_switch({'error': reason})
            return

        if transition['stage'] == 'request_disarm':
            client = getattr(self, '_drive_control', None)
            if client is None or not client.service_is_ready():
                return
            try:
                transition['disarm_requested_at'] = now
                transition['service_future'] = client.call_async(SetBool.Request(data=False))
                transition['stage'] = 'disarming'
            except Exception as exc:
                self._finish_control_source_switch({'error': f'drive disarm failed: {exc}'})
            return

        if transition['stage'] == 'disarming':
            future = transition['service_future']
            if future is None or not future.done():
                return
            try:
                response = future.result()
            except Exception as exc:
                self._finish_control_source_switch({'error': f'drive disarm failed: {exc}'})
                return
            if not response.success:
                self._finish_control_source_switch({
                    'error': response.message or 'firmware rejected drive disarm',
                })
                return
            transition['stage'] = 'awaiting_stop'
            transition['service_future'] = None
            return

        with self._lock:
            drive_seen = self._last_seen.get('drive_state', -math.inf)
        drive = self._drive_state.message(now)['payload']
        if transition['stage'] == 'awaiting_stop':
            if (
                drive is None or not drive['linked']
                or drive_seen < transition['disarm_requested_at']
                or drive_seen <= transition.get('retry_after_report', -math.inf)
                or drive['armed'] or drive['motion_enabled'] or drive['ps4_active']
                or self._stop_needed or self._goal_handle is not None or self._motion_pending
                or self._navigation.state in {'pending', 'active', 'canceling'}
            ):
                return
            if transition['target'] == 'ps4' and not (
                drive.get('ps4_receiver_ready') and drive.get('ps4_connected')
            ):
                self._finish_control_source_switch({
                    'error': 'connect the PS4 controller before releasing to PS4',
                })
                return
            client = getattr(self, '_drive_source_control', None)
            if client is None or not client.service_is_ready():
                return
            try:
                transition['source_requested_at'] = now
                transition['service_future'] = client.call_async(SetBool.Request(
                    data=transition['target'] == 'ps4',
                ))
                transition['stage'] = 'applying'
            except Exception as exc:
                self._finish_control_source_switch({'error': f'source request failed: {exc}'})
            return

        if transition['stage'] == 'applying':
            future = transition['service_future']
            if future is None or not future.done():
                return
            try:
                response = future.result()
            except Exception as exc:
                self._finish_control_source_switch({'error': f'source request failed: {exc}'})
                return
            if not response.success:
                if response.message == 'stop_burst_pending':
                    # The bridge has not sent SET_SOURCE. Recheck the lease and
                    # stopped/neutral state on a new report, within the same deadline.
                    transition['stage'] = 'awaiting_stop'
                    transition['service_future'] = None
                    transition['retry_after_report'] = now
                    return
                self._finish_control_source_switch({
                    'error': response.message or 'firmware source request was rejected',
                })
                return
            transition['stage'] = 'awaiting_confirmation'
            transition['service_future'] = None
            transition['deadline'] = now + 3.0
            return

        if transition['stage'] == 'awaiting_confirmation':
            if (
                drive is not None and drive['linked']
                and drive_seen >= transition['source_requested_at']
            ):
                if (
                    drive['control_source'] == transition['target']
                    and not drive['armed'] and not drive['motion_enabled']
                    and drive['ps4_active'] is False
                ):
                    self._finish_control_source_switch({})
                    return
                if drive['stop_reason'] == 'control_source_rejected':
                    self._finish_control_source_switch({
                        'error': 'firmware rejected source change; keep the robot stopped and check PS4 input',
                    })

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
        stop_types = (
            {'soft_stop', 'drive_disarm', '_operator_release'}
            if self._mode == 'robot' else {'soft_stop', '_operator_release'}
        )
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
                    'teleop_heartbeat', 'drive_arm', 'navigate_goal',
                    'set_drive_mode',
                } and (self._mode == 'robot' or command['type'] in {
                    'teleop_heartbeat', 'set_drive_mode',
                }):
                    response = {'error': 'command superseded by Stop'}
                else:
                    response = self._handle_command(command, future)
            except Exception as exc:  # keep malformed/runtime failures off web loop
                self.get_logger().error(f'Dashboard command failed: {exc}')
                response = {'error': str(exc)}
            if response is not None and not future.done():
                future.set_result(response)

        self._supervise_control_source_switch()

        with self._lock:
            freshness = dict(self._last_seen)
        if self._stop_needed:
            self._request_navigation_stop()
            next_command = (0.0, 0.0, 0.0)
        else:
            next_command = self._teleop.poll(time.monotonic(), freshness)
        if next_command is not None:
            self._velocity_publisher.publish(self._twist(next_command))
        self._flush_nav_diagnostics()

    def _record_nav_diagnostic(
        self,
        reason: str,
        detail: str | None = None,
        *,
        stop_command: str | None = None,
        stop_command_id: str | None = None,
        attempt: dict[str, Any] | None = None,
        terminal: bool = False,
        steady_ns: int | None = None,
    ) -> None:
        with self._lock:
            target = attempt if attempt is not None else self._current_nav_attempt
            if target is None:
                return
            if target['stop_event'] is not None:
                if not terminal or target['result_event'] is not None:
                    return
                event_name = 'nav_gateway_goal_result'
                target['result_event'] = True
            else:
                event_name = 'nav_gateway_goal_stop'
                target['stop_event'] = True
                if terminal:
                    target['result_event'] = True
            event = {
                'event': event_name,
                'steady_ns': steady_ns if steady_ns is not None else time.monotonic_ns(),
                'request_id': target['request_id'],
                'reason': reason,
                'detail': detail,
                'stop_command': stop_command,
                'stop_command_id': stop_command_id,
            }
            self._nav_diagnostics.append((target, event))

    def _flush_nav_diagnostics(self) -> None:
        with self._lock:
            events = self._nav_diagnostics
            self._nav_diagnostics = []
        for attempt, event in events:
            fields = [
                event['event'],
                f"steady_ns={event['steady_ns']}",
                f"request_id={event['request_id']!r}",
            ]
            goal_uuid = attempt.get('goal_uuid')
            if goal_uuid:
                fields.append(f'goal_uuid={goal_uuid}')
            fields.append(f"reason={event['reason']}")
            if event['stop_command']:
                fields.append(f"stop_command={event['stop_command']}")
            if event['stop_command_id']:
                fields.append(f"stop_command_id={event['stop_command_id']!r}")
            if event['detail']:
                fields.append(f"detail={event['detail']!r}")
            self._nav_diagnostic_sink.submit(' '.join(fields))

    def _dispatch_usb_lidar(
        self, command: dict[str, Any], completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        """Send a lease-authorized LiDAR request without blocking the ROS executor."""
        client = self._usb_lidar_client
        if client is None or not client.service_is_ready():
            return {'error': 'USB LiDAR bridge service is unavailable'}
        action = command['action']
        request_id = command['requestId']
        now = time.monotonic()
        with self._usb_lidar_lock:
            status = self._usb_lidar_state
            status_age = now - self._usb_lidar_status_received_at
            pending = list(self._usb_lidar_operations.items())

        generation = 0
        if action == 'start':
            if (not isinstance(status, dict) or status.get('kind') != 'status'
                    or not 0.0 <= status_age <= 0.25):
                return {'error': 'fresh USB LiDAR feedback is required to start'}
            flags = status['flags']
            if flags & 0x1B != 0x0B:
                return {'error': 'USB LiDAR link, hardware or PWM is not ready'}
            if status['owner'] != 'none' or status['motor_state'] not in {'stopped', 'fault'}:
                return {'error': 'USB LiDAR is owned or already running'}
            generation = status['generation']
        elif isinstance(status, dict) and type(status.get('generation')) is int:
            generation = status['generation']

        if pending:
            if action != 'stop' or any(op.action == 'stop' for _, (op, _) in pending):
                return {'error': 'another USB LiDAR action is awaiting ACK and feedback'}
            canceled = []
            with self._usb_lidar_lock:
                for old_id, (operation, old_completion) in list(self._usb_lidar_operations.items()):
                    if operation.action == 'start':
                        self._usb_lidar_operations.pop(old_id, None)
                        canceled.append((old_id, operation, old_completion))
            for old_id, operation, old_completion in canceled:
                result = operation.cancel('USB LiDAR STOP superseded the pending START')
                if not old_completion.done():
                    old_completion.set_result({'error': result['error']})

        operation = UsbLidarOperation(
            request_id, action, generation, started_at=now,
        )
        with self._usb_lidar_lock:
            if request_id in self._usb_lidar_operations:
                return {'error': 'USB LiDAR request ID is already pending'}
            self._usb_lidar_operations[request_id] = (operation, completion)
        request = UsbLidarCommand.Request()
        request.request_id = request_id
        request.action = action
        request.generation = generation
        try:
            service_future = client.call_async(request)
        except Exception as error:
            self._finish_usb_lidar_operation(
                request_id, operation,
                {'ok': False, 'error': f'USB LiDAR service call failed: {error}'},
            )
            return None

        def on_service_response(done) -> None:
            try:
                response = done.result()
                accepted, reason = response.accepted, response.reason
            except Exception as error:
                accepted, reason = False, f'USB LiDAR service response failed: {error}'
            with self._usb_lidar_lock:
                still_pending = self._usb_lidar_operations.get(request_id)
                result = None
                if still_pending is not None and still_pending[0] is operation:
                    result = operation.service_response(accepted, reason)
                    if result is None:
                        result = operation.recheck(time.monotonic())
            if result is not None:
                self._finish_usb_lidar_operation(request_id, operation, result)

        service_future.add_done_callback(on_service_response)
        return None

    def _on_usb_lidar_status(self, message: String) -> None:
        now = time.monotonic()
        try:
            event = validate_usb_lidar_event(json.loads(message.data))
        except (TypeError, ValueError, RecursionError):
            with self._usb_lidar_lock:
                self._usb_lidar_state = None
                self._usb_lidar_status_received_at = -math.inf
            return
        if not bridge_event_is_fresh(event, time.monotonic_ns()):
            return
        scan_age = math.inf
        if event['kind'] == 'status':
            with self._lock:
                last_scan = self._last_seen.get('scan', -math.inf)
            scan_age = now - last_scan
            if not math.isfinite(scan_age):
                scan_age = 1_000_000_000.0
        with self._usb_lidar_lock:
            if event['kind'] == 'status':
                self._usb_lidar_state = event
                self._usb_lidar_status_received_at = now
            else:
                self._usb_lidar_last_result = event
            tracked = self._usb_lidar_operations.get(event['request_id'])
            operation = tracked[0] if tracked is not None else None
            result = None
            if operation is not None:
                result = (
                    operation.on_result(event, now=now)
                    if event['kind'] == 'result'
                    else operation.on_status(event, scan_age_s=scan_age, now=now)
                )
        if operation is not None and result is not None:
            self._finish_usb_lidar_operation(event['request_id'], operation, result)

    def _finish_usb_lidar_operation(
        self, request_id: str, operation: UsbLidarOperation, result: dict,
    ) -> None:
        with self._usb_lidar_lock:
            tracked = self._usb_lidar_operations.get(request_id)
            if tracked is None or tracked[0] is not operation:
                return
            self._usb_lidar_operations.pop(request_id, None)
            completion = tracked[1]
        if completion.done():
            return
        completion.set_result(
            {'usb_lidar': result} if result.get('ok') else {'error': result.get('error', 'USB LiDAR failed')}
        )

    def _expire_usb_lidar_operations(self, now: float) -> None:
        lock = getattr(self, '_usb_lidar_lock', None)
        if lock is None:
            return
        expired = []
        with lock:
            for request_id, (operation, _completion) in list(self._usb_lidar_operations.items()):
                result = operation.expire(now)
                if result is not None:
                    expired.append((request_id, operation, result))
        for request_id, operation, result in expired:
            self._finish_usb_lidar_operation(request_id, operation, result)
            if operation.action == 'start':
                self._request_usb_lidar_stop('usb-lidar-timeout-stop')

    def _handle_command(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        kind = command['type']
        source_switch = getattr(self, '_source_switch', None)
        if source_switch is not None and kind not in {
            'soft_stop', 'drive_disarm', 'lidar_motor', 'set_control_source',
            '_operator_release',
        }:
            return {'error': 'control source switch is pending; motion controls are blocked'}
        if kind == 'set_control_source':
            return self._begin_control_source_switch(command, completion)
        if self._mode == 'robot' and kind in {
            'drive_arm', 'navigate_goal',
            'set_drive_mode', 'teleop_heartbeat',
        }:
            drive_cache = getattr(self, '_drive_state', None)
            drive = (
                drive_cache.message(time.monotonic())['payload']
                if drive_cache is not None else None
            )
            if drive is not None and drive.get('control_source') == 'ps4':
                return {'error': 'PS4 is the selected motion source'}
        if kind == 'teleop_heartbeat' and self.drive_mode == 'auto':
            return {'error': 'teleop is disabled in Auto mode'}
        if kind == 'navigate_goal' and self.drive_mode == 'manual':
            return {'error': 'navigation goals need Auto mode'}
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
            self._change_drive_mode(command['mode'])
            return {}
        if kind == '_operator_release':
            self._record_nav_diagnostic(
                'operator_release', stop_command=kind,
                stop_command_id=command.get('requestId'),
            )
            self._invalidate_mission('session_loss', terminal_state='fault')
            self._teleop.watchdog.stop(force=True)
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
            if source_switch is not None:
                # Lease teardown takes priority over an unconfirmed source switch.
                self._finish_control_source_switch({'error': 'operator released during switch'})
            if self._mode == 'robot':
                if self.drive_mode != 'manual':
                    self._change_drive_mode('manual')
                else:
                    self._stop_robot_motion()
                self._operator_release_disarm_ok = None
                self._operator_release_retry_at = time.monotonic()
            else:
                if self.drive_mode != 'manual':
                    self._change_drive_mode('manual')
                self._mode_canceled_goals.update(self._motion_pending)
                if self._goal_handle is not None and self._navigation.state == 'active':
                    self._handle_command({
                        'type': 'cancel_navigation',
                        'requestId': command['requestId'],
                    }, Future())
                self._operator_release_disarm_ok = True
            self._operator_release_completion = completion
            self._operator_release_command_started = True
            return None
        if self._stop_needed and kind in {
            'teleop_heartbeat', 'drive_arm', 'navigate_goal',
        }:
            return {'error': 'waiting for navigation to stop'}
        if kind == 'teleop_heartbeat':
            now = time.monotonic()
            with self._lock:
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
            if self._mode == 'robot' and command['action'] == 'stop':
                now = time.monotonic()
                drive = self._drive_state.message(now)['payload']
                error = lidar_motor_stop_error(
                    drive, self.drive_mode,
                    self._mission.state, 'idle',
                    self._hardware_status.message(now)['payload'],
                )
                if error is not None:
                    return {'error': error}
            if self._transport == 'usb_only':
                return self._dispatch_usb_lidar(command, completion)
            if self._lidar_link is None:
                return {'error': 'LiDAR motor control is not configured'}
            with self._lock:
                self._lidar_requests.append((command['action'], completion))
            self._lidar_wake.set()
            return None
        if kind in {'drive_arm', 'drive_disarm'}:
            if self._mode != 'robot':
                return {'error': 'drive control is available on the real robot'}
            if kind == 'drive_disarm':
                request_id = command.get('requestId')
                self._record_nav_diagnostic(
                    'rviz_stop' if isinstance(request_id, str)
                    and request_id.startswith('rviz-control-rviz-') else 'operator_disarm',
                    stop_command=kind, stop_command_id=request_id,
                )
                self._invalidate_mission('disarm', terminal_state='fault')
                if self.drive_mode == 'auto':
                    self._change_drive_mode('manual')
                else:
                    self._stop_robot_motion()
            return self._request_service(
                self._drive_control, SetBool.Request(data=kind == 'drive_arm'), completion,
            )
        if kind in {'soft_stop', '_disconnect_stop'}:
            request_id = command.get('requestId')
            self._record_nav_diagnostic(
                'rviz_stop' if kind == 'soft_stop' and isinstance(request_id, str)
                and request_id.startswith('rviz-control-rviz-') else
                'operator_stop' if kind == 'soft_stop' else 'operator_release',
                stop_command=kind, stop_command_id=request_id,
            )
            self._invalidate_mission('stop', terminal_state='canceled')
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
            self._record_nav_diagnostic(
                'explicit_cancel', stop_command=kind,
                stop_command_id=command.get('requestId'),
            )
            self._invalidate_mission('cancel', terminal_state='canceled')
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

    def _on_supervisor_lifecycle_readiness(self, message: String) -> None:
        now = time.monotonic()
        try:
            payload = json.loads(message.data)
            if type(payload['version']) is not int or payload['version'] != 1:
                raise ValueError('invalid lifecycle snapshot version')
            nodes = payload['nodes']
            if not isinstance(nodes, dict) or set(nodes) != set(self._supervisor_lifecycle_nodes):
                raise ValueError('incomplete lifecycle snapshot')
            samples = {}
            for name, state in nodes.items():
                active = state['active']
                stamp = state['sampled_at_monotonic']
                if type(active) is not bool:
                    raise ValueError('invalid lifecycle state')
                if stamp is None and not active:
                    samples[name] = (False, None)
                    continue
                if type(stamp) not in (float, int) or not math.isfinite(stamp):
                    raise ValueError('invalid lifecycle sample time')
                if not 0.0 <= stamp <= now:
                    raise ValueError('lifecycle sample outside the host clock')
                samples[name] = (active, stamp)
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            self._supervisor_lifecycle = None
            self._supervisor_start = None
        else:
            self._supervisor_lifecycle = (now, samples)
            stamp = payload.get('checked_at')
            blocker = payload.get('start_blocker')
            ready = payload.get('execution_ready')
            self._supervisor_start = (
                (stamp, blocker, ready) if type(stamp) in (float, int) and 0 <= stamp <= now
                and isinstance(blocker, str) and type(ready) is bool else None
            )

    def _start_readiness(self, now: float) -> tuple[str, bool]:
        decision = getattr(self, '_supervisor_start', None)
        if decision is None:
            return 'Supervisor readiness unavailable', False
        if not 0.0 <= now - decision[0] <= NAV2_LIFECYCLE_MAX_AGE_SECONDS:
            return 'Supervisor readiness stale', False
        return decision[1], decision[2] and not decision[1]

    def _nav2_lifecycle_unready(self, now: float) -> list[str]:
        supervisor_nodes = getattr(self, '_supervisor_lifecycle_nodes', ())
        if supervisor_nodes:
            snapshot = self._supervisor_lifecycle
            if (snapshot is None
                    or not 0.0 <= now - snapshot[0] <= NAV2_LIFECYCLE_MAX_AGE_SECONDS):
                return list(supervisor_nodes)
            samples = snapshot[1]
            unready = []
            for name in supervisor_nodes:
                active, stamp = samples[name]
                if (not active or stamp is None
                        or not 0.0 <= now - stamp <= NAV2_LIFECYCLE_MAX_AGE_SECONDS):
                    unready.append(name)
            return unready
        if not self._nav2_lifecycle_clients:
            return list(SINGLE_GOAL_NODES)
        return [
            name for name in self._nav2_lifecycle_clients
            if self._nav2_lifecycle_states.get(name) is not True
            or now - self._nav2_lifecycle_updated_at.get(name, -math.inf) > 1.0
        ]

    def _nav2_lifecycle_ready(self, now: float) -> bool:
        return not self._nav2_lifecycle_unready(now)

    def _request_service(
        self, client: Any, request: Any, completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        if not client.service_is_ready():
            return {'error': f'{client.srv_name} service is unavailable'}
        if completion.set_running_or_notify_cancel():
            drive_control = client is getattr(self, '_drive_control', None)
            if drive_control:
                self._drive_control_pending = True
            try:
                response = client.call_async(request)
            except Exception:
                if drive_control:
                    self._drive_control_pending = False
                raise
            response.add_done_callback(
                lambda result: self._on_service_response(
                    result, completion, drive_control=drive_control,
                )
            )
        return None

    def _on_service_response(
        self,
        future: Any,
        completion: Future[dict[str, Any]],
        *,
        drive_control: bool = False,
    ) -> None:
        if drive_control:
            self._drive_control_pending = False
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
        self._record_nav_diagnostic('navigation_stop_fallback')
        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        now = time.monotonic()
        if (self._navigation_stop.service_is_ready() or self._motion_pending
                or self._goal_handle is not None
                or self._drive_state.armed(now)):
            self._stop_needed = True
            self._request_navigation_stop(force=True)

    def _request_navigation_stop(self, *, force: bool = False) -> None:
        self._record_nav_diagnostic('navigation_stop_fallback')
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
        superseded = self._stop_needed
        if superseded:
            # A start may have reached ROS after the first stop. Keep
            # publishing mux-priority zero until the follow-up stops it.
            self._request_navigation_stop(force=True)
        return superseded

    def _on_collision_monitor_state(self, message: CollisionMonitorState) -> None:
        action = message.action_type
        polygon = message.polygon_name
        known_actions = {
            CollisionMonitorState.DO_NOTHING,
            CollisionMonitorState.STOP,
            CollisionMonitorState.SLOWDOWN,
            CollisionMonitorState.APPROACH,
            CollisionMonitorState.LIMIT,
        }
        if action not in known_actions or not isinstance(polygon, str):
            self._record_nav_diagnostic(
                'collision_monitor_invalid_state',
                f'action={action!r} polygon={polygon!r}',
            )
            self._mission_safety_fault(
                'stale_sensors', 'Collision Monitor published an invalid state',
            )
            return
        mission = getattr(self, '_mission', None)
        if mission is None:
            return
        if action == CollisionMonitorState.STOP:
            cause = 'stale_sensors' if polygon == 'invalid source' else 'hardware_fault'
            self._record_nav_diagnostic(
                'collision_monitor_invalid_source' if polygon == 'invalid source'
                else 'collision_monitor_stop',
                f'polygon={polygon!r}',
            )
            self._mission_safety_fault(cause, f'Collision Monitor STOP: {polygon}')
    def _mission_readiness_error(
        self,
        source: str,
        now: float,
    ) -> tuple[str, str] | None:
        if not self._operator_present(now):
            return 'session_loss', 'operator supervision is no longer present'
        if self.drive_mode != 'auto':
            return 'mode_change', 'mission is no longer in Auto mode'
        if self._stop_needed:
            return 'hardware_fault', 'navigation stop has not settled'
        with self._lock:
            freshness = dict(self._last_seen)
            map_snapshot = self._map
        if now - freshness.get('scan', -math.inf) > SCAN_MAX_AGE_S:
            return 'stale_sensors', 'LiDAR scan is stale'
        if not self._teleop.gate.is_fresh('odom', now, freshness):
            return 'stale_sensors', 'odometry is stale'
        if not self._teleop.gate.is_fresh('map_to_base', now, freshness):
            return 'localization_loss', 'map to base transform is stale'
        if not (
            map_snapshot['width'] > 0
            and map_snapshot['height'] > 0
            and len(map_snapshot['data']) == map_snapshot['width'] * map_snapshot['height']
        ):
            return 'localization_loss', 'active map is invalid'
        if self._mode == 'simulation':
            if not self._teleop.gate.is_fresh('controller', now, freshness):
                return 'hardware_fault', 'simulation drive controller is stale'
        else:
            drive = self._drive_state.message(now)['payload']
            if drive is None or not self._teleop.gate.is_fresh(
                'drive_state', now, freshness,
            ):
                return 'stale_sensors', 'robot drive feedback is stale'
            if not drive['linked']:
                return 'stale_sensors', 'robot drive link is lost'
            if not drive['armed']:
                return 'disarm', 'robot drive is disarmed'
            if not drive['auto_locked']:
                return 'hardware_fault', 'robot Auto safety lock is not active'
            if drive['stop_reason'] != 'none':
                return 'hardware_fault', 'robot reports a drive stop reason'
        if (
            getattr(self, '_supervisor_lifecycle_nodes', ())
            or getattr(self, '_nav2_lifecycle_clients', None)
        ) and not self._nav2_lifecycle_ready(now):
            return 'mode_change', 'one or more Nav2 lifecycle servers are inactive'
        if not self._navigate.server_is_ready():
            return 'mode_change', 'Nav2 navigate_to_pose action is unavailable'
        return None

    def _invalidate_mission(self, cause: str, *, terminal_state: str) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None or mission.state not in {'planning', 'navigating'}:
            return
        self._record_nav_diagnostic(cause)
        mission.invalidate(cause, terminal_state=terminal_state)

    def _mission_safety_fault(self, cause: str, reason: str) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None or mission.state not in {'planning', 'navigating'}:
            return
        self._record_nav_diagnostic(cause, reason)
        self._invalidate_mission(cause, terminal_state='fault')
        self._request_mission_goal_cancel()
        if cause == 'localization_loss' and getattr(self, '_mode', None) == 'simulation':
            self._log_sim_localization_fault(reason)

    def _log_sim_localization_fault(self, reason: str) -> None:
        # Preserve the specific readiness reason in CI; the operator state
        # intentionally groups localization failures under one terminal reason.
        now = time.monotonic()
        with self._lock:
            tf_last = self._last_seen.get('map_to_base', -math.inf)
            last_lookup = self._sim_tf_observation
            map_width, map_height = self._map['width'], self._map['height']
            map_cells = len(self._map['data'])
        lookup = (
            f'{last_lookup[1]} ({now - last_lookup[0]:.3f}s ago)'
            if last_lookup else 'not observed'
        )
        self.get_logger().warning(
            f'Gazebo localization fault: {reason}; '
            f'composed TF age={now - tf_last:.3f}s; latest TF lookup={lookup}; '
            f'map={map_width}x{map_height}, cells={map_cells}',
        )

    def _request_mission_goal_cancel(self) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None:
            return
        now = time.monotonic()
        if now < getattr(self, '_mission_cancel_retry_at', -math.inf):
            return
        navigation = self._navigation
        with self._lock:
            goal_handle = self._goal_handle
        if goal_handle is None:
            if navigation.state == 'pending':
                self._mission_cancel_pending = True
            return
        if navigation.state == 'active':
            error = navigation.begin_cancel(f'mission-{mission.mission_id or "safety"}')
            if error is not None:
                return
        elif navigation.state != 'canceling':
            return
        if getattr(self, '_mission_cancel_future', None) is not None:
            return
        try:
            future = goal_handle.cancel_goal_async()
        except Exception as exc:
            navigation.cancel_response(False)
            self._mission_cancel_pending = True
            self._mission_cancel_retry_at = now + 0.25
            self.get_logger().warning(f'Mission goal cancellation failed: {exc}')
            return
        self._mission_cancel_pending = False
        self._mission_cancel_future = future
        future.add_done_callback(self._on_mission_cancel_response)

    def _on_mission_cancel_response(self, future: Any) -> None:
        if future is not self._mission_cancel_future:
            return
        self._mission_cancel_future = None
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        self._navigation.cancel_response(accepted)
        self._mission_cancel_pending = not accepted
        self._mission_cancel_retry_at = (
            math.inf if accepted else time.monotonic() + 0.25
        )

    def _mission_tick(self) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None:
            return
        if getattr(self, '_mission_cancel_pending', False):
            self._request_mission_goal_cancel()
            return
        if mission.state not in {'planning', 'navigating'}:
            return
        now = time.monotonic()
        readiness = self._mission_readiness_error(mission.source or 'navigation', now)
        if readiness is not None:
            self._mission_safety_fault(*readiness)

    def _send_navigation_goal(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
        *,
        behavior_tree: str = '',
        mission_source: str | None = None,
    ) -> dict[str, Any] | None:
        if not self._navigate.server_is_ready():
            return {'error': 'Nav2 navigate_to_pose action is unavailable'}
        mission = getattr(self, '_mission', None)
        source = mission_source or 'navigation'
        if mission is not None:
            readiness = self._mission_readiness_error(source, time.monotonic())
            if readiness is not None:
                return {'error': readiness[1]}
        requested_goal = {
            'x': command['x'], 'y': command['y'], 'yaw': command['yaw'],
        }
        if mission is not None and not mission.start(
            command['requestId'], requested_goal, source=source,
        ):
            return {'error': 'another mission is active or the goal is invalid'}
        attempt = {
            'request_id': command['requestId'],
            'goal_uuid': None,
            'stop_event': None,
            'result_event': None,
        }
        with self._lock:
            error = self._navigation.begin_goal(command['requestId'])
            if error is None:
                self._current_nav_attempt = attempt
        if error is not None:
            if mission is not None:
                mission.goal_failed(error)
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
                response = self._navigation.goal_response(False, str(exc))
            if mission is not None:
                mission.goal_failed(str(exc))
            self._record_nav_diagnostic(
                'nav2_dispatch_error', str(exc), attempt=attempt, terminal=True,
            )
            return response
        self._motion_pending.add(future)
        future.add_done_callback(
            lambda response: self._on_goal_response(response, completion, attempt)
        )
        return None

    def _on_goal_response(
        self,
        future: Any,
        completion: Future[dict[str, Any]],
        attempt: dict[str, Any] | None = None,
    ) -> None:
        steady_ns = time.monotonic_ns()
        mission = getattr(self, '_mission', None)
        canceled_for_mode = future in self._mode_canceled_goals
        self._mode_canceled_goals.discard(future)
        superseded = self._motion_response(future)
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Nav2 rejected dashboard goal: {exc}')
            with self._lock:
                response = self._navigation.goal_response(False, str(exc))
            if mission is not None:
                mission.goal_rejected(str(exc))
            if self._mission_cancel_pending:
                self._mission_cancel_pending = False
                self._mission_cancel_retry_at = -math.inf
            if not completion.done():
                completion.set_result(response)
            if attempt is not None:
                self._record_nav_diagnostic(
                    'nav2_goal_response_error', str(exc), attempt=attempt,
                    terminal=True, steady_ns=steady_ns,
                )
            return
        if not handle.accepted:
            with self._lock:
                response = self._navigation.goal_response(False)
            rejection = 'Nav2 rejected the navigation goal'
            if mission is not None:
                mission.goal_rejected(rejection)
            if self._mission_cancel_pending:
                self._mission_cancel_pending = False
                self._mission_cancel_retry_at = -math.inf
            if not completion.done():
                completion.set_result(response)
            if attempt is not None:
                self._record_nav_diagnostic(
                    'nav2_goal_rejected', 'accepted=false', attempt=attempt,
                    terminal=True, steady_ns=steady_ns,
                )
            return
        with self._lock:
            self._goal_handle = handle
            if attempt is not None:
                try:
                    attempt['goal_uuid'] = bytes(handle.goal_id.uuid).hex()
                except Exception:
                    attempt['goal_uuid'] = None
            response = self._navigation.goal_response(True)
        if mission is not None and mission.state == 'planning':
            mission.goal_accepted()
        if not completion.done():
            completion.set_result(
                {'error': 'command superseded by Stop'} if superseded else
                {'error': 'command superseded by Manual mode'} if canceled_for_mode else response
            )
        if mission is not None and self._mission_cancel_pending:
            self._request_mission_goal_cancel()
        elif canceled_for_mode:
            self._handle_command({
                'type': 'cancel_navigation', 'requestId': 'drive-mode',
            }, Future())
        result = handle.get_result_async()
        result.add_done_callback(
            lambda response: self._on_nav_result(response, attempt=attempt)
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
        attempt: dict[str, Any] | None = None,
    ) -> None:
        steady_ns = time.monotonic_ns()
        error = None
        try:
            result = future.result()
            status = result.status
        except Exception as exc:
            result = None
            error = str(exc)
            status = GoalStatus.STATUS_ABORTED
        try:
            error_code = getattr(getattr(result, 'result', None), 'error_code', None)
        except Exception:
            error_code = None
        state = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(status, 'failed')
        with self._lock:
            self._navigation.finish(state)
            self._goal_handle = None
            if self._current_nav_attempt is attempt:
                self._current_nav_attempt = None
        self._mission_cancel_pending = False
        self._mission_cancel_retry_at = -math.inf
        self._mission_cancel_future = None
        mission = getattr(self, '_mission', None)
        if mission is not None and mission.state == 'navigating':
            if state == 'succeeded':
                mission.goal_reached()
            elif state == 'failed':
                mission.goal_failed('Nav2 aborted the active goal')
            else:
                mission.goal_failed('Nav2 canceled the active goal unexpectedly')
        detail = f'status={status} state={state} error_code={error_code!r}'
        if error is not None:
            detail += f' result_error={error!r}'
        if attempt is not None:
            self._record_nav_diagnostic(
                'nav2_result_error' if error is not None else f'nav2_{state}',
                detail, attempt=attempt, terminal=True, steady_ns=steady_ns,
            )

    def _health_tick(self) -> None:
        expire_usb_lidar = getattr(self, '_expire_usb_lidar_operations', None)
        if callable(expire_usb_lidar):
            expire_usb_lidar(time.monotonic())
        if self._controllers.service_is_ready() and (
            self._controller_request is None or self._controller_request.done()
        ):
            self._controller_request = self._controllers.call_async(ListControllers.Request())
            self._controller_request.add_done_callback(self._on_controllers)
        if getattr(self, '_supervisor_lifecycle_nodes', ()):
            return
        # Nav2 creates its action endpoint while configuring BT Navigator.
        # Poll only that lifecycle state until it is active; querying every
        # managed node during ordered bringup can disrupt its transitions.
        if not self._navigate.server_is_ready():
            return
        now = time.monotonic()
        bt_active = (
            self._nav2_lifecycle_states.get('bt_navigator') is True
            and now - self._nav2_lifecycle_updated_at.get(
                'bt_navigator', -math.inf,
            ) <= 1.0
        )
        all_active = all(
            self._nav2_lifecycle_states.get(name) is True
            and now - self._nav2_lifecycle_updated_at.get(name, -math.inf) <= 1.0
            for name in self._nav2_lifecycle_clients
        )
        if all_active:
            poll_names = tuple(self._nav2_lifecycle_clients)
        elif bt_active:
            poll_names = tuple(
                name for name in self._nav2_lifecycle_clients
                if name != 'bt_navigator'
            )
        else:
            poll_names = ('bt_navigator',)

        for name in poll_names:
            client = self._nav2_lifecycle_clients[name]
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

    def _should_poll_lidar(self) -> bool:
        now = time.monotonic()
        if self._operator_present(now):
            return True
        with self._lock:
            # Keep the radar alive for a brief handoff while the drive remains armed.
            return self._drive_state.armed(now) and now - self._last_operator_at <= 6.0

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
        if self.context.ok():
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._navigate.destroy()
        self._flush_nav_diagnostics()
        self._nav_diagnostic_sink.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    # Keep the context alive for the final zero on Ctrl+C.
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.SIGTERM)
    node: DashboardGateway | None = None
    executor: MultiThreadedExecutor | None = None
    try:
        node = DashboardGateway()
        # A scan can wait for its exact-stamp transform. Keep that wait from
        # blocking gateway readiness callbacks while TF and scan callbacks run.
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
