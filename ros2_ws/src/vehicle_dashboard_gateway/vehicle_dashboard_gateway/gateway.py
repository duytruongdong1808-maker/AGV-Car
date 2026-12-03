"""ROS 2 node backing the local mecanum robot dashboard."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future
import copy
from datetime import datetime
import json
import math
from pathlib import Path
import secrets
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import LoadMap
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
from slam_toolbox.srv import DeserializePoseGraph, Reset, SaveMap, SerializePoseGraph
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vehicle_operator_interfaces.srv import ClaimOperator, OperatorCommand
from vehicle_operator_interfaces.srv import ReleaseOperator, RenewOperator, SetExtraBuffer
from visualization_msgs.msg import MarkerArray

from .drive_state import DriveStateCache
from .exploration import ExplorationRun
from .frames import apply_ros_transform_2d, occupancy_grid_payload
from .frames import transform_to_pose_2d
from .frontier import GridSnapshot, is_path_clear, is_valid_viewpoint, select_viewpoint
from .hardware_status import HardwareStatusCache, map_base_path
from .map_catalog import (
    create_saved_map_metadata, list_saved_maps, resolve_saved_map,
    resolve_saved_map_bundle,
)
from .mission_manager import MissionManager
from .lidar_motor import LidarMotorLink
from .manual_clearance import BASELINE_CLEARANCE_M, MAX_MANUAL_CLEARANCE_M, SCAN_FRESHNESS_S
from .manual_clearance import ManualClearanceGuard, transform_scan_points
from .mapping_coverage import MappingCoverage, select_bootstrap_viewpoint
from .navigation import NavigationLifecycle
from .operator_session import OperatorSession
from .safety import DASHBOARD_CMD_TOPIC, ROBOT_ROS_MAX_AGE, RosFreshnessGate
from .safety import lidar_motor_stop_error, unlinked_drive_is_stationary
from .safety import TeleopSafety, TeleopWatchdog
from .safety import TransformStampTracker
from .security import load_json_object
from .transforms import downsample_points, try_laser_scan_to_points
from .protocol import ProtocolError, RVIZ_MISSION_COMMANDS, validate_command
from .runtime_mode import RuntimeModeSupervisor
from .web_server import DashboardWebServer


EXPLORATION_MAP_MAX_AGE = 3.0
EXPLORATION_SCAN_MAX_AGE = 1.5
EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS = 100_000_000
MAP_LOAD_TIMEOUT_S = 10.0
MAP_EXTEND_TIMEOUT_S = 20.0
SLAM_GRAPH_VISUALIZATION_MAX_AGE = 15.0
# Keep the accepted scan correction inside slam.yaml's configured matcher window.
SLAM_RESTORE_POSITION_TOLERANCE_M = 0.5
SLAM_RESTORE_YAW_TOLERANCE_RAD = 0.349
SLAM_GRAPH_ANCHOR_TOLERANCE_M = 0.5
MISSION_CLEARANCE_DWELL_S = 1.0
RUNTIME_MODE_STOP_TIMEOUT_S = 5.0
RUNTIME_MODE_DISARM_TIMEOUT_S = 3.0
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
        self.declare_parameter('runtime_mode_manager_enabled', False)
        self.declare_parameter('runtime_topology_sim', True)
        self.declare_parameter('runtime_topology_use_sim_time', True)
        self.declare_parameter('runtime_topology_readiness_timeout', 60.0)
        self.declare_parameter('runtime_topology_nav_motion_model', 'default')
        self.declare_parameter('max_lidar_points', 360)
        self.declare_parameter('lidar_radar_url', '')
        self.declare_parameter('lidar_radar_token', '')
        self.declare_parameter('maps_directory', '~/maps')
        self.declare_parameter('explore_enabled', False)
        self.declare_parameter('explore_behavior_tree', '')
        self.declare_parameter('return_home_behavior_tree', '')
        self.declare_parameter('explore_clearance_m', 0.0)
        self.declare_parameter('explore_start_footprint_half_length_m', 0.0)
        self.declare_parameter('explore_start_footprint_half_width_m', 0.0)
        self.declare_parameter('explore_auto_save_on_complete', False)
        self.declare_parameter('explore_return_home_on_complete', False)
        self.declare_parameter('operator_lease_timeout', 1.0)

        mode = str(self.get_parameter('robot_mode').value)
        if mode not in {'simulation', 'robot'}:
            raise ValueError("robot_mode must be 'simulation' or 'robot'")
        self._mode = mode
        self._runtime_mode_enabled = bool(
            self.get_parameter('runtime_mode_manager_enabled').value
        )
        self._runtime_mode_supervisor: RuntimeModeSupervisor | None = None
        self._runtime_mode_status = 'starting' if self._runtime_mode_enabled else 'unavailable'
        self._runtime_mode_reason: str | None = None
        self._runtime_mode_transition: dict[str, Any] | None = None
        self._runtime_mode_current: str | None = None
        self._runtime_topology_sim = bool(self.get_parameter('runtime_topology_sim').value)
        self._runtime_topology_use_sim_time = bool(
            self.get_parameter('runtime_topology_use_sim_time').value
        )
        self._runtime_topology_readiness_timeout = float(
            self.get_parameter('runtime_topology_readiness_timeout').value
        )
        if (
            not math.isfinite(self._runtime_topology_readiness_timeout)
            or self._runtime_topology_readiness_timeout <= 0.0
        ):
            raise ValueError('runtime topology readiness timeout must be positive and finite')
        self._runtime_topology_nav_motion_model = str(
            self.get_parameter('runtime_topology_nav_motion_model').value
        )
        self._operator_sessions = OperatorSession(
            float(self.get_parameter('operator_lease_timeout').value)
        )
        self._operator_release_queued = False
        self._rviz_autonomy: dict[str, Any] | None = None
        self._rviz_coverage = None
        self._rviz_bootstrapped = False
        self._rviz_coverage_scan_receipt = -1
        self._rviz_working_map_reset = False
        self._rviz_reset_uncertain = False
        self._coverage_scan = None
        self._operator_release_completion: Future[dict[str, Any]] | None = None
        self._operator_release_command_started = False
        self._operator_release_disarm: Any = None
        self._drive_control_pending = False
        self._operator_release_disarm_ok: bool | None = None
        self._operator_release_started_at = -math.inf
        self._operator_release_retry_at = -math.inf
        self._explore_enabled = bool(self.get_parameter('explore_enabled').value)
        self._explore_auto_save_on_complete = bool(
            self.get_parameter('explore_auto_save_on_complete').value
        )
        self._explore_return_home_on_complete = bool(
            self.get_parameter('explore_return_home_on_complete').value
        )
        if self._explore_auto_save_on_complete and not self._explore_enabled:
            raise ValueError('automatic map save on completion needs exploration enabled')
        if self._explore_return_home_on_complete and not self._explore_enabled:
            raise ValueError('automatic Return Home on completion needs exploration enabled')
        self._explore_behavior_tree = str(
            self.get_parameter('explore_behavior_tree').value
        )
        self._return_home_behavior_tree = str(
            self.get_parameter('return_home_behavior_tree').value
        ).strip()
        if self._explore_return_home_on_complete and not self._return_home_behavior_tree:
            raise ValueError(
                'automatic Return Home requires a known-space behavior tree'
            )
        self._explore_clearance_m = float(
            self.get_parameter('explore_clearance_m').value
        )
        if not math.isfinite(self._explore_clearance_m) or self._explore_clearance_m < 0.0:
            raise ValueError('explore_clearance_m must be finite and nonnegative')
        start_half_length = self.get_parameter(
            'explore_start_footprint_half_length_m',
        ).value
        start_half_width = self.get_parameter(
            'explore_start_footprint_half_width_m',
        ).value
        self._explore_start_footprint = (
            float(start_half_length), float(start_half_width),
        )
        self._manual_clearance = None
        if self._mode == 'robot' and all(
            math.isfinite(value) and value > 0.0 for value in self._explore_start_footprint
        ):
            self._manual_clearance = ManualClearanceGuard(*self._explore_start_footprint)
        if self._explore_enabled and (
            not all(math.isfinite(value) and value > 0.0
                    for value in self._explore_start_footprint)
        ):
            raise ValueError(
                'enabled exploration needs a valid start footprint'
            )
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
        self._last_scan_rejection: str | None = 'no valid LiDAR scan received'
        self._pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self._velocity = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self._stationary_since_ros_ns = None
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
        self._localization_active_at = -math.inf
        self._map_base_stamp = TransformStampTracker()
        self._navigation = NavigationLifecycle()
        self._mission = MissionManager(
            clearance_dwell_s=MISSION_CLEARANCE_DWELL_S,
        )
        self._mission_exploration_session_id: int | None = None
        self._mission_wait_started_at = -math.inf
        self._mission_last_scan_receipt = 0
        self._mission_cancel_future: Any = None
        self._mission_cancel_retry_at = -math.inf
        self._mission_cancel_pending = False
        self._collision_monitor_action_type: int | None = None
        self._collision_monitor_polygon_name: str | None = None
        self._collision_monitor_updated_at = -math.inf
        self._exploration = ExplorationRun()
        self._exploration_remaining_frontiers: int | None = None
        self._exploration_map_save_status = 'not_requested'
        self._exploration_map_save_message: str | None = None
        self._exploration_map_save_session_id = 0
        self._exploration_return_home_status = 'not_requested'
        self._exploration_return_home_message: str | None = None
        self._exploration_return_home_session_id = 0
        self._exploration_return_home_canceled = False
        self._exploration_return_home_preparing = False
        self._exploration_return_home_plan_future: Any = None
        self._exploration_return_home_result_future: Any = None
        self._source_switch: dict[str, Any] | None = None
        self._last_source_switch_result = {'status': 'unavailable', 'reason': ''}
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
        self._operator_state_publisher = self.create_publisher(
            String, '/robot/operator/state', map_qos,
        )
        self._operator_map_manager_publisher = self.create_publisher(
            String, '/robot/operator/map_manager', map_qos,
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
        self.create_subscription(
            OccupancyGrid, '/operator/saved_map', self._on_saved_map_preview, map_qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/slam_toolbox/pose', self._on_slam_pose, 10,
        )
        self.create_subscription(
            MarkerArray, '/slam_toolbox/graph_visualization', self._on_slam_graph, 10,
        )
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
        self._amcl_state = self.create_client(GetState, '/amcl/get_state')
        self._controller_request: Any = None
        self._amcl_request: Any = None
        self._nav2_lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in EXPLORATION_NAV2_LIFECYCLE_NODES
        }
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
            self._extra_buffer_control = self.create_client(
                SetExtraBuffer, '/robot/drive/set_extra_buffer',
            )
            self._drive_source_control = self.create_client(
                SetBool, '/robot/drive/set_control_source',
            )
            self._home_services = {
                'return_home': self.create_client(Trigger, '/robot/return_home/start'),
                'prepare_managed_return_home': self.create_client(
                    Trigger, '/robot/return_home/prepare_managed',
                ),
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
        self._map_catalog_cache_at = -math.inf
        self._map_catalog_cache: list[dict[str, object]] = []
        self._map_catalog_error: str | None = None
        self._map_load_pending: dict[str, Any] | None = None
        self._map_load_status = 'not_requested'
        self._map_load_message: str | None = None
        self._loaded_map_name: str | None = None
        self._home_requires_revalidation = False
        self._exploration_home_pose: dict[str, float] | None = None
        self._exploration_home_pending = False
        self._exploration_home_completion: Future[dict[str, Any]] | None = None
        self._map_load_completed_at: float | None = None
        self._initial_pose_after_map_at: float | None = None
        self._map_extend_pending: dict[str, Any] | None = None
        self._map_extend_status = 'not_requested'
        self._map_extend_message: str | None = None
        self._map_extend_lockout = False
        self._map_preview_pending: dict[str, Any] | None = None
        self._map_preview_receipt = 0
        self._map_preview: dict[str, object] | None = None
        self._map_preview_loaded_name: str | None = None
        self._map_preview_map_id: str | None = None
        self._map_preview_graph_node_count: int | None = None
        self._map_preview_graph_anchors: list[dict[str, int | float]] | None = None
        self._map_preview_graph_edges: list[dict[str, float]] | None = None
        self._map_preview_status = 'not_requested'
        self._map_preview_message: str | None = None
        self._scan_receipt = 0
        self._scan_stamp_ns = 0
        self._slam_pose: dict[str, float] | None = None
        self._slam_pose_stamp_ns = 0
        self._slam_graph_receipt = 0
        self._slam_graph_node_count: int | None = None
        self._slam_graph_nodes: list[dict[str, int | float]] | None = None
        self._slam_graph_edges: list[dict[str, float]] | None = None
        self._slam_graph_updated_at = -math.inf
        self._slam_graph_stamp_ns = 0
        self._map_base_stamp_ns = 0
        self._save_map_client = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self._reset_working_map_client = self.create_client(Reset, '/slam_toolbox/reset')
        self._serialize_map_client = self.create_client(
            SerializePoseGraph, '/slam_toolbox/serialize_map'
        )
        self._deserialize_map_client = self.create_client(
            DeserializePoseGraph, '/slam_toolbox/deserialize_map'
        )
        self._map_preview_client = self.create_client(
            LoadMap, '/saved_map_server/load_map'
        )
        self._map_load_client = self.create_client(LoadMap, '/map_server/load_map')
        self._initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10,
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
            connect_client=self._connect_dashboard,
            renew_client=self._renew_dashboard,
            disconnect_client=self._disconnect_dashboard,
            session_dispatch=self._dispatch_dashboard,
        )
        self._web.start()
        if self._runtime_mode_enabled:
            self._runtime_mode_supervisor = RuntimeModeSupervisor(
                sim=self._runtime_topology_sim,
                use_sim_time=self._runtime_topology_use_sim_time,
                real_robot=self._mode == 'robot',
                explore=self._explore_enabled,
                readiness_timeout=self._runtime_topology_readiness_timeout,
                nav_motion_model=self._runtime_topology_nav_motion_model,
            )
            self._runtime_mode_reason = 'preparing the initial Mapping topology'
            self._runtime_mode_transition = self._new_runtime_mode_transition(
                'mapping', startup=True,
            )
        if self._lidar_link is not None:
            threading.Thread(target=self._lidar_worker, daemon=True).start()
        self.get_logger().info('Dashboard gateway is listening on loopback only.')
        self.get_logger().info(f'Open the dashboard: {self._web.launch_url}')

    @staticmethod
    def _completed_future(result: dict[str, Any]) -> Future[dict[str, Any]]:
        future: Future[dict[str, Any]] = Future()
        future.set_result(result)
        return future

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
        if not self._operator_sessions.renew(client_id, lease_id):
            return False, 'operator lease expired', None
        rviz_only = (
            command['type'] in RVIZ_MISSION_COMMANDS or command['type'] == 'set_extra_buffer'
        )
        if rviz_only and not client_id.startswith('rviz-'):
            return False, 'this command requires the RViz operator panel', None
        if rviz_only or command['type'] == 'set_manual_clearance':
            command = dict(
                command,
                _operator_client_id=client_id,
                _operator_lease_id=lease_id,
            )
        return True, '', self.dispatch(command)

    def _connect_dashboard(self, client_id: str) -> str:
        result = self._claim_operator(client_id)
        return str(result['lease_id']) if result['granted'] else ''

    def _renew_dashboard(self, client_id: str, lease_id: str) -> bool:
        return self._renew_operator(client_id, lease_id)

    def _disconnect_dashboard(self, client_id: str, lease_id: str) -> None:
        self._begin_operator_release(client_id, lease_id)

    def _dispatch_dashboard(
        self,
        command: dict[str, Any],
        client_id: str,
        lease_id: str,
    ) -> Future[dict[str, Any]]:
        kind = command['type']
        if kind in {'set_manual_clearance', 'set_extra_buffer'}:
            return self._completed_future({
                'error': 'clearance can only be changed from the RViz control panel',
            })
        if kind == 'claim_operator':
            result = self._claim_operator(client_id)
            if result['granted']:
                self._web.update_operator_lease(client_id, str(result['lease_id']))
                return self._completed_future({})
            return self._completed_future({'error': str(result['reason'])})
        if kind == 'release_operator':
            future = self._begin_operator_release(client_id, lease_id)
            if future is None:
                return self._completed_future({'error': 'operator lease is not owned by this client'})
            future.add_done_callback(
                lambda _result: self._web.update_operator_lease(client_id, '')
            )
            return future
        accepted, reason, future = self._submit_operator_command(
            command, client_id, lease_id,
        )
        return future if accepted and future is not None else self._completed_future(
            {'error': reason},
        )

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
        if (command['type'] == 'set_manual_clearance'
                and not request.client_id.startswith('rviz-')):
            response.accepted = False
            response.reason = 'manual clearance can only be changed from the RViz control panel'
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
            return completion

    def _operator_api_tick(self) -> None:
        now = time.monotonic()
        expired_owner = self._operator_sessions.expire(now=now)
        state = self._operator_sessions.state(now=now)
        guard = getattr(self, '_manual_clearance', None)
        if guard is not None and (
            expired_owner is not None or state['handoff_pending'] or not state['owner_present']
        ):
            guard.reset('operator ownership lost')
        if expired_owner is not None or (
            state['handoff_pending']
            and self._operator_release_completion is None
            and now >= self._operator_release_retry_at
        ):
            self._queue_operator_release()
        self._advance_operator_release(now)
        self._supervise_runtime_mode_transition(now)

        payload = self.snapshot()
        payload.pop('map', None)
        message = String()
        message.data = json.dumps({
            'version': 1,
            'type': 'operator_state',
            'payload': payload,
        }, separators=(',', ':'))
        self._operator_state_publisher.publish(message)
        map_manager = String()
        map_manager.data = json.dumps(
            self._map_manager_message(), separators=(',', ':')
        )
        self._operator_map_manager_publisher.publish(map_manager)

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
        sample = None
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
        guard = getattr(self, '_manual_clearance', None)
        if guard is not None and (
            sample is None or not sample['armed'] or sample['control_source'] != 'rviz'
        ):
            guard.reset('drive disarmed or RViz no longer owns the source')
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
        guard = getattr(self, '_manual_clearance', None)
        if guard is not None:
            guard.reset('Auto mode selected' if mode == 'auto' else 'Manual mode changed')
        if mode == 'manual':
            self._invalidate_mission('mode_change', terminal_state='canceled')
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
        present = self._operator_present()
        if present:
            with self._lock:
                self._last_operator_at = time.monotonic()
        elif self.drive_mode == 'auto':
            # Nobody can watch Auto any more: give the PS4 back before any
            # return home starts. Cancel only the browser goal so the outage
            # policy can still trigger L1 and preserve an existing return.
            self._invalidate_mission('session_loss', terminal_state='fault')
            self._change_drive_mode('manual', cancel_operator_only=True)
        self._operator_publisher.publish(Bool(data=present))

    def _operator_present(self, now: float | None = None) -> bool:
        sessions = getattr(self, '_operator_sessions', None)
        if sessions is not None:
            state = sessions.state(now=now)
            return bool(state['owner_present'])
        return bool(self._web.has_clients)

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
                and (
                    getattr(self, '_return_start', None) is not None
                    or getattr(self, '_exploration_return_home_preparing', False)
                )
                and not getattr(self, '_exploration_return_home_canceled', False)
            )
            mission = getattr(self, '_mission', None)
            managed_return_active = (
                mission is not None and mission.source == 'return_home'
                and mission.state in {
                    'planning', 'navigating', 'waiting_for_obstacle',
                    'verifying_clearance', 'resuming', 'paused',
                }
            )
            if not auto_return_pending and not managed_return_active:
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
        if getattr(self, '_map_load_pending', None) is not None:
            self._maybe_finish_map_load(payload, receipt)
        if getattr(self, '_map_extend_pending', None) is not None:
            self._maybe_finish_map_extend(receipt)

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
        )
        if points is None:
            self._discard_scan('scan contains no usable range points')
            return
        display_points = downsample_points(points, self._max_lidar_points)
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                message.header.frame_id.lstrip('/'),
                Time.from_msg(message.header.stamp),
                timeout=Duration(seconds=1.0),
            )
            map_points = apply_ros_transform_2d(display_points, transform)
            coverage = getattr(self, '_rviz_coverage', None)
            coverage_scan = None if coverage is None else (
                (transform.transform.translation.x, transform.transform.translation.y),
                tuple((point['x'], point['y']) for point in apply_ros_transform_2d(points, transform)),
            )
        except (TransformException, TypeError, ValueError) as exc:
            detail = f'{type(exc).__name__}: {exc}'
            self._discard_scan(
                'map-to-LiDAR TF lookup failed: ' + detail[:160]
            )
            return
        manual_guard = getattr(self, '_manual_clearance', None)
        if manual_guard is not None:
            try:
                base_transform = self._tf_buffer.lookup_transform(
                    'base_footprint',
                    message.header.frame_id.lstrip('/'),
                    Time.from_msg(message.header.stamp),
                    timeout=Duration(seconds=0.0),
                )
                base_points = transform_scan_points(points, base_transform)
            except (TransformException, TypeError, ValueError) as exc:
                manual_guard.invalidate_scan(
                    'LiDAR-to-base_footprint TF lookup failed: '
                    f'{type(exc).__name__}: {exc}'[:160]
                )
            else:
                received_at = time.monotonic()
                scan_now_ros_ns = self.get_clock().now().nanoseconds
                acquisition_age_s = (scan_now_ros_ns - stamp_ns) / 1_000_000_000.0
                if not -0.1 <= acquisition_age_s <= SCAN_FRESHNESS_S:
                    manual_guard.invalidate_scan(
                        'scan acquisition timestamp is stale or in the future'
                    )
                else:
                    acquisition_at = received_at - max(0.0, acquisition_age_s)
                    manual_guard.update_scan(
                        base_points,
                        acquisition_at,
                        transform_valid=True,
                    )
        with self._lock:
            self._lidar = map_points
            self._last_seen['scan'] = time.monotonic()
            self._last_scan_rejection = None
            self._scan_receipt += 1
            self._coverage_scan = coverage_scan
            self._scan_stamp_ns = stamp_ns
            pending = self._map_extend_pending
            if (
                pending is not None
                and pending['service_succeeded']
                and self._scan_receipt > pending['start_scan_receipt']
                and pending['first_scan_stamp_ns'] is None
            ):
                pending['first_scan_stamp_ns'] = stamp_ns
        if pending is not None:
            self._maybe_finish_map_extend(self._map_receipt)

    def _discard_scan(self, reason: str = 'invalid or stale scan') -> None:
        """Clear stale map points and remove LiDAR from the freshness gate."""
        with self._lock:
            self._lidar = []
            self._last_seen.pop('scan', None)
            self._last_scan_rejection = reason
        manual_guard = getattr(self, '_manual_clearance', None)
        if manual_guard is not None:
            manual_guard.invalidate_scan(reason)

    def _on_odom(self, message: Odometry) -> None:
        twist = message.twist.twist
        velocity = (
            float(twist.linear.x),
            float(twist.linear.y),
            float(twist.angular.z),
        )
        if not all(math.isfinite(value) for value in velocity):
            with self._lock:
                self._stationary_since_ros_ns = None
            self.get_logger().warning('Discarding odometry with non-finite velocity')
            return
        with self._lock:
            receipt = time.monotonic()
            if not self._teleop.gate.is_fresh('odom', receipt, self._last_seen):
                self._stationary_since_ros_ns = None
            # Use receipt time: a delayed scan acquired before the last
            # observed stop must not establish stationary clearance.
            if any(abs(value) > 0.01 for value in velocity):
                self._stationary_since_ros_ns = None
            elif getattr(self, '_stationary_since_ros_ns', None) is None:
                self._stationary_since_ros_ns = self.get_clock().now().nanoseconds
            self._velocity = {
                'vx': velocity[0],
                'vy': velocity[1],
                'wz': velocity[2],
            }
            self._last_seen['odom'] = receipt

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
            self._map_base_stamp_ns = (
                transform.header.stamp.sec * 1_000_000_000
                + transform.header.stamp.nanosec
            )
            if self._map_base_stamp.observe(
                transform.header.stamp.sec,
                transform.header.stamp.nanosec,
            ):
                self._last_seen['map_to_base'] = time.monotonic()
        if getattr(self, '_map_extend_pending', None) is not None:
            self._maybe_finish_map_extend(self._map_receipt)

    def _on_slam_pose(self, message: PoseWithCovarianceStamped) -> None:
        stamp_ns = (
            message.header.stamp.sec * 1_000_000_000
            + message.header.stamp.nanosec
        )
        pose_message = message.pose.pose
        position = pose_message.position
        orientation = pose_message.orientation
        quaternion_norm = math.sqrt(
            orientation.x * orientation.x + orientation.y * orientation.y
            + orientation.z * orientation.z + orientation.w * orientation.w
        )
        if (
            message.header.frame_id.lstrip('/') != 'map'
            or stamp_ns <= 0
            or not all(math.isfinite(float(value)) for value in (
                position.x, position.y, quaternion_norm,
            ))
            or quaternion_norm <= 1e-9
        ):
            return
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        with self._lock:
            if stamp_ns <= self._slam_pose_stamp_ns:
                return
            self._slam_pose = {
                'x': float(position.x), 'y': float(position.y), 'yaw': yaw,
            }
            self._slam_pose_stamp_ns = stamp_ns
        if getattr(self, '_map_extend_pending', None) is not None:
            self._maybe_finish_map_extend(self._map_receipt)

    def _on_slam_graph(self, message: MarkerArray) -> None:
        node_markers = [
            marker for marker in message.markers
            if marker.ns == 'slam_toolbox' and marker.action == 0
        ]
        edge_markers = [
            marker for marker in message.markers
            if marker.ns == 'slam_toolbox_edges' and marker.action == 0
        ]
        node_count = len(node_markers)
        nodes = []
        for marker in node_markers:
            pose = getattr(marker, 'pose', None)
            position = getattr(pose, 'position', None)
            node_id = getattr(marker, 'id', None)
            try:
                x = float(getattr(position, 'x', math.nan))
                y = float(getattr(position, 'y', math.nan))
            except (TypeError, ValueError):
                nodes = None
                break
            if (
                type(node_id) is not int
                or not math.isfinite(x)
                or not math.isfinite(y)
            ):
                nodes = None
                break
            nodes.append({'id': node_id, 'x': x, 'y': y})
        edges = []
        for marker in edge_markers:
            points = getattr(marker, 'points', None)
            if points is None or len(points) % 2:
                edges = None
                break
            for index in range(0, len(points), 2):
                source, target = points[index:index + 2]
                try:
                    x1, y1 = float(source.x), float(source.y)
                    x2, y2 = float(target.x), float(target.y)
                except (AttributeError, TypeError, ValueError):
                    edges = None
                    break
                if not all(math.isfinite(value) for value in (x1, y1, x2, y2)):
                    edges = None
                    break
                edges.append({'x1': x1, 'y1': y1, 'x2': x2, 'y2': y2})
            if edges is None:
                break
        marker_stamps = [
            marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec
            for marker in node_markers if getattr(marker, 'header', None) is not None
        ]
        with self._lock:
            self._slam_graph_stamp_ns = (
                min(marker_stamps) if marker_stamps and len(marker_stamps) == node_count else 0
            )
            self._slam_graph_node_count = node_count
            self._slam_graph_nodes = nodes
            self._slam_graph_edges = edges
            self._slam_graph_updated_at = time.monotonic()
            self._slam_graph_receipt += 1
        if getattr(self, '_map_extend_pending', None) is not None:
            self._maybe_finish_map_extend(self._map_receipt)

    def _metadata_graph_node_anchors(
        self,
        graph_node_count: int | None,
        nodes: list[dict[str, int | float]] | None,
    ) -> list[dict[str, int | float]] | None:
        if (
            type(graph_node_count) is not int
            or graph_node_count < 2
            or nodes is None
            or len(nodes) != graph_node_count
        ):
            return None
        ordered = sorted(nodes, key=lambda node: node['id'])
        if len({node['id'] for node in ordered}) != graph_node_count:
            return None
        return ordered

    def _metadata_graph_edge_anchors(
        self,
        edges: list[dict[str, float]] | None,
    ) -> list[dict[str, float]] | None:
        if not isinstance(edges, list) or not edges:
            return None
        return edges

    def _slam_graph_anchors_match(
        self,
        expected: list[dict[str, int | float]] | None,
        actual: list[dict[str, int | float]] | None,
    ) -> bool:
        if not isinstance(expected, list) or len(expected) < 2 or actual is None:
            return False
        actual_by_id = {node['id']: node for node in actual}
        if len(actual_by_id) != len(actual):
            return False
        return all(
            anchor['id'] in actual_by_id
            and math.hypot(
                actual_by_id[anchor['id']]['x'] - anchor['x'],
                actual_by_id[anchor['id']]['y'] - anchor['y'],
            ) <= SLAM_GRAPH_ANCHOR_TOLERANCE_M
            for anchor in expected
        )

    def _slam_graph_edges_match(
        self,
        expected: list[dict[str, float]] | None,
        actual: list[dict[str, float]] | None,
    ) -> bool:
        if not isinstance(expected, list) or not expected or actual is None:
            return False
        unmatched = list(actual)
        for expected_edge in expected:
            match_index = next((
                index for index, actual_edge in enumerate(unmatched)
                if min(
                    max(
                        math.hypot(actual_edge['x1'] - expected_edge['x1'],
                                   actual_edge['y1'] - expected_edge['y1']),
                        math.hypot(actual_edge['x2'] - expected_edge['x2'],
                                   actual_edge['y2'] - expected_edge['y2']),
                    ),
                    max(
                        math.hypot(actual_edge['x1'] - expected_edge['x2'],
                                   actual_edge['y1'] - expected_edge['y2']),
                        math.hypot(actual_edge['x2'] - expected_edge['x1'],
                                   actual_edge['y2'] - expected_edge['y1']),
                    ),
                ) <= SLAM_GRAPH_ANCHOR_TOLERANCE_M
            ), None)
            if match_index is None:
                return False
            unmatched.pop(match_index)
        return True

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
                'drive_status': (
                    self._drive_state.message(now)['payload']
                    if self._mode == 'robot' and hasattr(self, '_drive_state') else None
                ),
                'hardware_status': (
                    self._hardware_status.message(now)['payload']
                    if self._mode == 'robot' and hasattr(self, '_hardware_status') else None
                ),
                'lidar_status': copy.deepcopy(getattr(self, '_lidar_state', None)),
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
                'mission': self._mission.snapshot(),
                'autonomy': self._rviz_autonomy_snapshot(),
                'exploration': self._exploration.snapshot(
                    can_start=self._exploration.can_start,
                ),
                'operator': self._operator_sessions.state(now=now),
                'control_source': self._control_source_snapshot(now),
                'manual_clearance': (
                    self._manual_clearance.snapshot(now)
                    if self._manual_clearance is not None else {
                        'scope': 'rviz_manual_only',
                        'baseline_m': BASELINE_CLEARANCE_M,
                        'maximum_m': MAX_MANUAL_CLEARANCE_M,
                        'selected_m': BASELINE_CLEARANCE_M,
                        'supplemental_active': False,
                        'ready': False,
                        'blocked': False,
                        'reason': (
                            'real robot mode is required'
                            if self._mode != 'robot' else 'robot footprint profile unavailable'
                        ),
                        'scan_age_s': None,
                    }
                ),
            }
        return payload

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
        if drive['control_source'] == command['source']:
            return {}

        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._stop_robot_motion()
        self._invalidate_mission('control source switch', terminal_state='canceled')
        self._cancel_auto_return_home('control source switch')
        self._invalidate_exploration('control source switch')
        if self.drive_mode != 'manual':
            self._change_drive_mode('manual')
        self._source_switch = {
            'target': command['source'],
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
                or drive['armed'] or drive['motion_enabled'] or drive['ps4_active']
            ):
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
                if drive['control_source'] == transition['target']:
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
            {'soft_stop', 'drive_disarm', '_operator_release', 'stop_autonomy'}
            if self._mode == 'robot' else {'soft_stop', '_operator_release', 'stop_autonomy'}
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
                    'teleop_heartbeat', 'drive_arm', 'return_home', 'navigate_goal',
                    'set_drive_mode', 'set_manual_clearance', 'set_extra_buffer',
                    'start_exploration', 'start_mapping', 'resume_mapping', 'operator_navigate_goal',
                    'operator_return_home',
                } and (self._mode == 'robot' or command['type'] in {
                    'teleop_heartbeat', 'set_drive_mode', 'start_exploration', 'start_mapping',
                    'resume_mapping', 'operator_navigate_goal', 'operator_return_home',
                }):
                    response = {'error': 'command superseded by Stop'}
                else:
                    response = self._handle_command(command, future)
            except Exception as exc:  # keep malformed/runtime failures off web loop
                self.get_logger().error(f'Dashboard command failed: {exc}')
                response = {'error': str(exc)}
            if response is not None and not future.done():
                future.set_result(response)

        if getattr(self, '_rviz_autonomy', None) is not None:
            self._supervise_rviz_autonomy(time.monotonic())
        self._supervise_exploration(time.monotonic())
        self._supervise_auto_return_home(time.monotonic())
        if getattr(self, '_map_load_pending', None) is not None:
            self._supervise_map_load(time.monotonic())
        if getattr(self, '_map_preview_pending', None) is not None:
            self._supervise_map_preview(time.monotonic())
        if getattr(self, '_map_extend_pending', None) is not None:
            self._supervise_map_extend(time.monotonic())
        self._supervise_control_source_switch()

        now = time.monotonic()
        manual_clearance_active = self._prepare_manual_clearance(now)

        with self._lock:
            freshness = dict(self._last_seen)
        if self._stop_needed:
            self._request_navigation_stop()
            next_command = (0.0, 0.0, 0.0)
        else:
            next_command = self._teleop.poll(now, freshness)
        if next_command is not None:
            if manual_clearance_active and self._manual_clearance is not None:
                next_command = self._manual_clearance.apply(next_command, now)
                if self._manual_clearance.take_command_reset_required():
                    self._teleop.watchdog.stop(force=True)
                    next_command = (0.0, 0.0, 0.0)
            self._velocity_publisher.publish(self._twist(next_command))

    def _prepare_manual_clearance(self, now: float) -> bool:
        guard = getattr(self, '_manual_clearance', None)
        if guard is None:
            return False
        state = guard.snapshot(now)
        if guard.take_command_reset_required():
            self._teleop.watchdog.stop(force=True)
        if self._mode != 'robot' or self.drive_mode != 'manual' or self._stop_needed:
            guard.reset('Manual RViz clearance is not active')
            if state['supplemental_active']:
                self._teleop.watchdog.stop(force=True)
            return False
        drive = self._drive_state.message(now)['payload']
        if (drive is None or not drive['linked'] or not drive['armed']
                or drive['control_source'] != 'rviz'
                or getattr(self, '_source_switch', None) is not None):
            guard.reset('fresh armed RViz drive status is required')
            if state['supplemental_active']:
                self._teleop.watchdog.stop(force=True)
            return False
        return True

    def _set_manual_clearance(self, command: dict[str, Any]) -> dict[str, Any]:
        if self._mode != 'robot':
            return {'error': 'manual clearance is available only on the real robot'}
        if self._stop_needed:
            return {'error': 'manual clearance cannot change while a safety stop is pending'}
        client_id = command.get('_operator_client_id')
        lease_id = command.get('_operator_lease_id')
        sessions = getattr(self, '_operator_sessions', None)
        if (not isinstance(client_id, str) or not isinstance(lease_id, str)
                or sessions is None or not sessions.authorize(client_id, lease_id)
                or not sessions.renew(client_id, lease_id)):
            return {'error': 'operator lease expired before manual clearance was applied'}
        if self.drive_mode != 'manual' or getattr(self, '_source_switch', None) is not None:
            return {'error': 'manual clearance requires the stable Manual mode'}
        guard = getattr(self, '_manual_clearance', None)
        if guard is None:
            return {'error': 'manual clearance needs the calibrated robot footprint profile'}
        now = time.monotonic()
        drive = self._drive_state.message(now)['payload']
        if drive is None or not drive['linked'] or not drive['armed']:
            return {'error': 'manual clearance requires a fresh linked and armed drive'}
        if drive['control_source'] != 'rviz':
            return {'error': 'manual clearance applies only while RViz owns motion'}
        error = guard.set_clearance(
            command['clearance_m'], mode=self.drive_mode,
            control_source=drive['control_source'], owns_lease=True, now=now,
        )
        return {'error': error} if error is not None else {}

    def _handle_command(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        kind = command['type']
        managed = getattr(self, '_rviz_autonomy', None)
        if kind in {'start_mapping', 'resume_mapping', 'stop_autonomy', 'remove_working_map',
                    'operator_navigate_goal', 'operator_return_home'}:
            return self._handle_rviz_autonomy(command, completion)
        if managed is not None:
            active = managed['state'] in {'preparing', 'running', 'returning'}
            if kind == 'pause_exploration' and active and managed['kind'] in {'refresh', 'advance'}:
                self._return_rviz_to_ps4(managed, 'paused', 'Mapping paused')
                return {}
            if kind in {'soft_stop', 'drive_disarm', '_operator_release'} or (
                kind == 'cancel_return_home' and managed['kind'] == 'home'
            ):
                if active or managed['state'] == 'paused':
                    self._return_rviz_to_ps4(managed, 'stopped', 'Autonomous mission canceled')
                    if kind == 'cancel_return_home':
                        return {}
            if (active or getattr(self, '_rviz_reset_uncertain', False)) and kind in {
                'teleop_heartbeat', 'drive_arm', 'set_control_source', 'set_drive_mode',
                'start_exploration', 'resume_exploration', 'navigate_goal', 'return_home',
                'load_map', 'extend_map', 'switch_map_mode',
            } and not managed.get('dispatching'):
                return {'error': 'motion or map commands are interlocked by the RViz mission'}
        guard = getattr(self, '_manual_clearance', None)
        if guard is not None and kind in {
            'soft_stop', 'drive_disarm', '_operator_release', 'set_control_source',
        }:
            guard.reset(f'{kind} cleared supplemental Manual clearance')
        source_switch = getattr(self, '_source_switch', None)
        if source_switch is not None and kind not in {
            'soft_stop', 'drive_disarm', 'lidar_motor', 'set_control_source',
        }:
            return {'error': 'control source switch is pending; motion controls are blocked'}
        if kind == 'set_control_source':
            return self._begin_control_source_switch(command, completion)
        if kind == 'set_manual_clearance':
            return self._set_manual_clearance(command)
        if kind == 'set_extra_buffer':
            client = getattr(self, '_extra_buffer_control', None)
            if client is None:
                return {'error': 'extra LiDAR buffer is available on the robot only'}
            if not self._operator_sessions.authorize(
                command.get('_operator_client_id', ''), command.get('_operator_lease_id', ''),
            ):
                return {'error': 'extra LiDAR buffer requires a live RViz operator lease'}
            request = SetExtraBuffer.Request(enabled=command['enabled'], cm=command['cm'])
            return self._request_service(client, request, completion)
        if self._mode == 'robot' and kind in {
            'drive_arm', 'navigate_goal', 'return_home', 'start_exploration',
            'set_drive_mode', 'teleop_heartbeat',
        }:
            drive_cache = getattr(self, '_drive_state', None)
            drive = (
                drive_cache.message(time.monotonic())['payload']
                if drive_cache is not None else None
            )
            if drive is not None and drive.get('control_source') == 'ps4':
                return {'error': 'PS4 is the selected motion source'}
        runtime_error = self._runtime_mode_command_error(kind)
        if runtime_error is not None:
            return {'error': runtime_error}
        if kind == 'switch_map_mode':
            return self._switch_runtime_mode(command, completion)
        if (
            getattr(self, '_map_load_pending', None) is not None
            and kind in {
                'drive_arm', 'return_home', 'navigate_goal', 'start_exploration',
                'teleop_heartbeat', 'set_home',
            }
        ):
            return {'error': 'map loading is in progress'}
        if (
            getattr(self, '_map_preview_pending', None) is not None
            and kind in {
                'drive_arm', 'return_home', 'navigate_goal', 'start_exploration',
                'teleop_heartbeat', 'set_drive_mode', 'set_home', 'save_map',
                'load_map', 'preview_map', 'set_initial_pose', 'extend_map',
            }
        ):
            return {'error': 'saved map preview is in progress; keep the robot stopped'}
        if (
            getattr(self, '_map_extend_pending', None) is not None
            or getattr(self, '_map_extend_lockout', False)
        ) and kind in {
            'drive_arm', 'return_home', 'navigate_goal', 'start_exploration',
            'teleop_heartbeat', 'set_drive_mode', 'set_home', 'save_map', 'load_map',
            'set_initial_pose', 'extend_map', 'preview_map',
        }:
            return {
                'error': 'map extension is in progress or its outcome is unknown; '
                'keep the robot stopped and disarmed',
            }
        if kind == 'teleop_heartbeat' and self.drive_mode == 'auto':
            return {'error': 'teleop is disabled in Auto mode'}
        if kind == 'navigate_goal' and self.drive_mode == 'manual':
            return {'error': 'navigation goals need Auto mode'}
        if kind == 'start_exploration':
            if not self._explore_enabled:
                return {'error': 'autonomous mapping is disabled'}
            if not self._exploration.can_start or getattr(
                self, '_exploration_home_pending', False,
            ):
                return {'error': 'an exploration session is already active or starting'}
            now = time.monotonic()
            readiness_error = self._exploration_readiness_error(now, for_start=True)
            if readiness_error is not None:
                return {'error': readiness_error}
            start_pose = dict(self._pose)
            if managed is not None and managed.get('dispatching') and managed.get('resume'):
                return self._start_exploration_session(
                    managed.get('saved_home') or start_pose,
                    progress=managed.get('saved_progress'),
                )
            if self._mode == 'robot':
                client = getattr(self, '_home_services', {}).get('set_home')
                if client is None or not client.service_is_ready():
                    return {
                        'error': 'Return Home supervisor is unavailable to record this mission Home',
                    }
                self._exploration_home_pending = True
                self._exploration_home_completion = completion
                try:
                    future = client.call_async(Trigger.Request())
                except Exception as exc:
                    self._exploration_home_pending = False
                    self._exploration_home_completion = None
                    return {'error': f'could not record the Auto Mapping Home pose: {exc}'}
                future.add_done_callback(
                    lambda response: self._on_exploration_home_set(
                        response, completion, start_pose,
                    )
                )
                return None
            return self._start_exploration_session(start_pose)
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
            mission = getattr(self, '_mission', None)
            if mission is not None and mission.source == 'exploration':
                mission.pause()
            if not self._exploration.pause() and self._exploration.state != 'paused':
                return {'error': 'exploration is not running'}
            if (
                mission is not None and mission.state == 'paused'
                and not mission.needs_cancel and mission.mission_id is not None
            ):
                self._exploration.goal_paused(mission.mission_id)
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
            mission = getattr(self, '_mission', None)
            held_goal = (
                mission is not None and mission.state == 'paused'
                and mission.source == 'exploration'
            )
            if held_goal and not mission.resume_explicit(readiness_ok=True):
                return {'error': 'held mission is not ready for explicit resume'}
            if not self._exploration.resume(
                now=time.monotonic(), map_receipt=self._map_receipt,
            ):
                if held_goal:
                    mission.goal_failed(
                        self._exploration.reason or 'exploration cannot resume',
                    )
                return {'error': self._exploration.reason or 'exploration cannot resume'}
            if held_goal:
                result = self._resume_held_mission_goal()
                if result is not None:
                    return result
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
        if kind == '_operator_release':
            self._invalidate_mission('session_loss', terminal_state='fault')
            self._cancel_auto_return_home('operator handoff')
            self._invalidate_exploration('operator handoff')
            self._teleop.watchdog.stop(force=True)
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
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
            'teleop_heartbeat', 'drive_arm', 'return_home', 'navigate_goal',
            'set_manual_clearance', 'start_exploration',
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
            if self._mode == 'robot' and command['action'] == 'stop':
                now = time.monotonic()
                drive = self._drive_state.message(now)['payload']
                error = lidar_motor_stop_error(
                    drive, self.drive_mode,
                    self._mission.state, self._exploration.state,
                    self._hardware_status.message(now)['payload'],
                )
                if error is not None:
                    return {'error': error}
            with self._lock:
                self._lidar_requests.append((command['action'], completion))
            self._lidar_wake.set()
            return None
        if kind == 'save_map':
            return self._save_map(completion)
        if kind == 'load_map':
            return self._load_saved_map(command['name'], completion)
        if kind == 'preview_map':
            return self._preview_saved_map(command, completion)
        if kind == 'extend_map':
            return self._extend_saved_map(command, completion)
        if kind == 'set_initial_pose':
            return self._set_initial_pose(command)
        if kind in {'drive_arm', 'drive_disarm'}:
            if self._mode != 'robot':
                return {'error': 'drive control is available on the real robot'}
            if kind == 'drive_disarm':
                self._invalidate_mission('disarm', terminal_state='fault')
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
            mission = getattr(self, '_mission', None)
            if kind == 'return_home':
                if (
                    mission is not None and mission.source == 'return_home'
                    and mission.state in {
                        'planning', 'navigating', 'waiting_for_obstacle',
                        'verifying_clearance', 'resuming', 'paused',
                    }
                ):
                    return {'error': 'Return Home is already in progress'}
                self._invalidate_mission('cancel', terminal_state='canceled')
            elif (
                kind == 'cancel_return_home' and mission is not None
                and mission.source == 'return_home'
            ):
                self._invalidate_mission('cancel', terminal_state='canceled')
            if kind == 'return_home' and getattr(
                self, '_home_requires_revalidation', False,
            ):
                return {'error': 'set Home again after loading a different map'}
            if kind == 'set_home' and getattr(
                self, '_home_requires_revalidation', False,
            ):
                now = time.monotonic()
                if getattr(self, '_rviz_working_map_reset', False):
                    operation_error = self._map_operation_error(now, required_mode='mapping')
                else:
                    operation_error = self._map_operation_error(now)
                if operation_error is not None:
                    return {'error': operation_error}
                if (self._loaded_map_name is None
                        and not getattr(self, '_rviz_working_map_reset', False)):
                    return {
                        'error': 'confirm the loaded map update before setting Home',
                    }
                initial_pose_at = self._initial_pose_after_map_at
                with self._lock:
                    freshness = dict(self._last_seen)
                localized_at = freshness.get('map_to_base', -math.inf)
                if initial_pose_at is None or localized_at < initial_pose_at:
                    return {
                        'error': 'set an initial pose and wait for fresh localization before setting Home',
                    }
                if not self._teleop.gate.is_fresh('map_to_base', now, freshness):
                    return {'error': 'localization transform is stale; wait before setting Home'}
                if now - freshness.get('map', -math.inf) >= EXPLORATION_MAP_MAX_AGE:
                    return {'error': 'map is stale; wait before setting Home'}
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
            response = self._request_service(
                self._home_services[kind], Trigger.Request(), completion, kind == 'return_home',
            )
            if response is None and kind == 'set_home':
                completion.add_done_callback(self._on_set_home_completed)
            return response
        if kind in {'soft_stop', '_disconnect_stop'}:
            self._invalidate_mission('stop', terminal_state='canceled')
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
            mission = getattr(self, '_mission', None)
            canceling_held_goal = (
                mission is not None
                and mission.state in {'waiting_for_obstacle', 'paused'}
                and self._navigation.state not in {'pending', 'active', 'canceling'}
            )
            self._invalidate_mission('cancel', terminal_state='canceled')
            if exploration is not None and exploration.state in {
                'running', 'stopping', 'paused',
            }:
                self._invalidate_exploration('operator canceled exploration')
                return {}
            if canceling_held_goal:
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

    def _rviz_autonomy_snapshot(self) -> dict[str, str | None]:
        run = getattr(self, '_rviz_autonomy', None)
        if run is None:
            return {'state': 'idle', 'kind': None, 'reason': None}
        return {key: run[key] for key in ('state', 'kind', 'reason')}

    def _handle_rviz_autonomy(self, command, completion):
        now = time.monotonic()
        if not self._operator_sessions.authorize(
            command['_operator_client_id'], command['_operator_lease_id'], now=now,
        ):
            return {'error': 'RViz operator lease expired'}
        action = command['type']
        current = self._rviz_autonomy
        if action in {'stop_autonomy', 'remove_working_map'}:
            if action == 'remove_working_map' and not self._reset_working_map_client.service_is_ready():
                return {'error': 'start SLAM Mapping before removing the working map'}
            if current is None or current['state'] not in {'preparing', 'running', 'returning', 'paused'}:
                current = {'kind': 'reset' if action == 'remove_working_map' else None,
                           'completion': None}
                self._rviz_autonomy = current
            elif current.get('reset'):
                return {'error': 'working map reset is in progress'}
            self._return_rviz_to_ps4(current, 'stopped', 'Stopping autonomous motion')
            if action == 'remove_working_map':
                current['reset'] = True
                current['completion'] = completion
                return None
            return {}

        resume = action == 'resume_mapping'
        if resume and (current is None or current['state'] != 'paused'):
            return {'error': 'mapping is not paused'}
        if not resume and current is not None and current['state'] in {
            'preparing', 'running', 'returning', 'paused',
        }:
            return {'error': 'finish or stop the current RViz mission'}
        if getattr(self, '_rviz_reset_uncertain', False):
            return {'error': 'SLAM did not confirm reset; remove the working map again'}
        if any(getattr(self, name, None) for name in (
            '_map_extend_pending', '_map_extend_lockout', '_map_load_pending',
            '_map_preview_pending', '_runtime_mode_transition',
        )):
            return {'error': 'a map operation is pending or its outcome is unknown'}
        if not self._runtime_mode_motion_settled(now):
            return {'error': 'wait for navigation to stop before starting a new mission'}
        kind = (
            current['kind'] if resume else command['mode'] if action == 'start_mapping'
            else 'goal' if action == 'operator_navigate_goal' else 'home'
        )
        if kind in {'refresh', 'advance'} and (
            not self._explore_enabled or self._map_mode_name() != 'mapping'
        ):
            return {'error': 'start SLAM with exploration enabled before using Mapping'}
        if kind == 'advance' and not resume and (
            (self._slam_graph_node_count or 0) > 1
            or (self._map['data'] and self._slam_graph_node_count is None)
        ):
            return {'error': 'confirm Remove map before starting from an empty map'}
        if kind == 'home' and getattr(self, '_home_requires_revalidation', False):
            return {'error': 'set Home for the current map before returning'}
        if not resume:
            self._rviz_coverage = None
            self._rviz_bootstrapped = False
            self._rviz_coverage_scan_receipt = self._scan_receipt
        run = {
            'kind': kind, 'state': 'preparing', 'reason': 'Waiting for sensors and Nav2',
            'command': command, 'completion': completion, 'step': 'sensors',
            'deadline': now + 60.0, 'future': None, 'resume': resume,
            'started_ros_ns': self.get_clock().now().nanoseconds,
        }
        if resume:
            run['saved_progress'] = current.get('saved_progress')
            run['saved_home'] = current.get('saved_home')
        if kind == 'refresh' and 'name' in command:
            restore = Future()
            result = self._extend_saved_map(command, restore)
            if result is not None:
                return result
            run.update(step='restore', future=restore, reason='Restoring selected pose graph')
        self._rviz_autonomy = run
        return None

    def _return_rviz_to_ps4(self, run, terminal, reason):
        if run.get('state') == 'returning':
            if terminal != 'paused':
                run['terminal'] = terminal
            return
        if terminal == 'paused' and run.get('state') == 'running':
            run['saved_progress'] = self._exploration.progress(time.monotonic())
            run['saved_home'] = self._exploration_home_pose
        if run.get('step') == 'arm_request':
            run['settling_arm_future'] = run['future']
        transition = getattr(self, '_source_switch', None)
        if (transition is not None and transition['target'] == 'rviz'
                and transition['stage'] in {'request_disarm', 'disarming', 'awaiting_stop'}):
            self._finish_control_source_switch({'error': reason})
        completion = run.get('completion')
        if completion is not None and not completion.done():
            completion.set_result({'error': reason})
        run.update(state='returning', terminal=terminal, reason=reason,
                   completion=None, future=None, retry_at=-math.inf)
        self._change_drive_mode('manual')
        if self._mode == 'robot':
            self._stop_robot_motion()
            if self._drive_control.service_is_ready():
                try:
                    self._drive_control.call_async(SetBool.Request(data=False))
                except (RuntimeError, TypeError) as exc:
                    self.get_logger().warning(f'RViz handoff disarm request failed: {exc}')

    def _settle_rviz_handoff(self, run, now):
        late_arm = run.get('settling_arm_future')
        if late_arm is not None:
            if not late_arm.done():
                return
            run.pop('settling_arm_future')
            # A previous disarm may have completed before this arm. Require
            # drive feedback received after the arm future settled.
            run['arm_settled_at'] = now
        if run.get('reset') and run.get('reset_sent_at') is not None:
            self._observe_working_map_reset(run, now)
            return
        if not self._runtime_mode_motion_settled(now):
            return
        if self._mode == 'robot':
            if self._source_switch is not None:
                return
            drive = self._drive_state.message(now)['payload']
            with self._lock:
                drive_seen = self._last_seen.get('drive_state', -math.inf)
            if (drive is None or not drive['linked']
                    or drive_seen < run.get('arm_settled_at', -math.inf)):
                run['reason'] = 'Waiting for drive feedback before confirming PS4 handoff'
                return
            if drive['control_source'] != 'ps4' or drive['armed'] or drive['motion_enabled']:
                if now >= run['retry_at']:
                    run['retry_at'] = now + 1.0
                    if drive['control_source'] != 'ps4':
                        self._begin_control_source_switch({'source': 'ps4'}, Future())
                    elif self._drive_control.service_is_ready():
                        self._drive_control.call_async(SetBool.Request(data=False))
                return
            if run.get('reset') and drive['ps4_active']:
                run['reason'] = 'Release PS4 controls before resetting the working map'
                return
        if run.get('reset'):
            with self._lock:
                stationary = self._teleop.gate.is_fresh('odom', now, self._last_seen) and all(
                    abs(self._velocity[axis]) <= 0.01 for axis in ('vx', 'vy', 'wz')
                )
            if not stationary or any(getattr(self, name, None) for name in (
                '_map_extend_pending', '_map_load_pending', '_map_preview_pending',
                '_map_save_pending', '_runtime_mode_transition',
            )):
                run['reason'] = 'Waiting for the robot and map operations to settle'
                return
            if not self._reset_working_map_client.service_is_ready():
                self._finish_working_map_reset(run, 'SLAM Toolbox reset service is unavailable')
                return
            self._rviz_reset_uncertain = True
            run.update(reset_sent_at=now, reset_receipt=self._map_receipt,
                       reason='Resetting the working map')
            try:
                run['future'] = self._reset_working_map_client.call_async(
                    Reset.Request(pause_new_measurements=False),
                )
            except Exception as exc:
                self._finish_working_map_reset(run, f'SLAM reset request failed: {exc}')
            return
        run['state'] = run['terminal']
        if run['state'] != 'paused':
            self._rviz_coverage = None

    def _observe_working_map_reset(self, run, now):
        if now - run['reset_sent_at'] >= 20.0:
            self._finish_working_map_reset(run, 'SLAM did not confirm a fresh map after reset')
            return
        future = run['future']
        if not future.done():
            return
        if not run.get('reset_confirmed'):
            try:
                response = future.result()
                if response.result != Reset.Response.RESULT_SUCCESS:
                    self._finish_working_map_reset(run, 'SLAM Toolbox rejected reset')
                    return
            except Exception as exc:
                self._finish_working_map_reset(run, f'SLAM reset failed: {exc}')
                return
            with self._lock:
                self._map = {'width': 0, 'height': 0, 'resolution': 0.0, 'origin': {}, 'data': ()}
                self._map_revision += 1
                self._last_seen.pop('map', None)
                self._map_ros_stamp_ns = None
                run['reset_receipt'] = self._map_receipt
            self._map_preview = None
            self._map_preview_loaded_name = None
            self._map_preview_map_id = None
            self._map_preview_status = 'not_requested'
            self._loaded_map_name = None
            self._exploration_home_pose = None
            self._home_requires_revalidation = True
            self._initial_pose_after_map_at = now
            self._rviz_working_map_reset = True
            self._rviz_coverage = None
            self._rviz_bootstrapped = False
            run.update(reset_confirmed=True,
                       reset_confirmed_ros_ns=self.get_clock().now().nanoseconds)
            return
        if self._rviz_reset_has_fresh_map(run):
            self._finish_working_map_reset(run, None)

    def _rviz_reset_has_fresh_map(self, run):
        with self._lock:
            cutoff = run['reset_confirmed_ros_ns']
            return (
                self._map_receipt > run['reset_receipt']
                and bool(self._map['data'])
                and (self._map_ros_stamp_ns or 0) > cutoff
                and self._slam_graph_stamp_ns > cutoff
                and self._slam_graph_node_count == 1
            )

    def _finish_working_map_reset(self, run, error):
        self._rviz_reset_uncertain = bool(error and run.get('reset_sent_at') is not None)
        run.update(state='blocked' if error else 'completed',
                   reason=error or 'Fresh working map started', reset=False)
        completion = run['completion']
        if completion is not None and not completion.done():
            completion.set_result({'error': error} if error else {})

    def _supervise_rviz_autonomy(self, now):
        run = self._rviz_autonomy
        if run['state'] == 'returning':
            self._settle_rviz_handoff(run, now)
            return
        if run['state'] not in {'preparing', 'running'}:
            return
        command = run['command']
        if not self._operator_sessions.authorize(
            command['_operator_client_id'], command['_operator_lease_id'], now=now,
        ):
            self._return_rviz_to_ps4(run, 'stopped', 'RViz operator lease lost')
            return
        drive = self._drive_state.message(now)['payload'] if self._mode == 'robot' else None
        if drive is not None and drive.get('ps4_active'):
            self._return_rviz_to_ps4(run, 'stopped', 'PS4 took control')
            return
        if run['state'] == 'running':
            if self._mode == 'robot' and (
                drive is None or not drive['linked'] or not drive['armed']
                or drive['control_source'] != 'rviz'
            ):
                self._return_rviz_to_ps4(run, 'stopped', 'Autonomous drive authority was lost')
            elif run['kind'] in {'refresh', 'advance'}:
                if self._exploration.state in {'completed', 'blocked', 'stopped'}:
                    self._return_rviz_to_ps4(run, self._exploration.state,
                                             self._exploration.reason or 'Mapping finished')
            elif run['kind'] == 'goal':
                if self._navigation.state not in {'pending', 'active', 'canceling'} and (
                    self._mission.state not in {
                        'planning', 'navigating', 'paused', 'waiting_for_obstacle',
                        'verifying_clearance', 'resuming',
                    }
                ):
                    state = 'completed' if self._navigation.state == 'succeeded' else 'stopped'
                    self._return_rviz_to_ps4(run, state, 'Navigation finished')
            elif self._drive_state.returning_home(now):
                run['home_observed'] = True
            elif run.get('home_observed') or now >= run['deadline']:
                self._return_rviz_to_ps4(run, 'stopped', 'Return Home finished or stopped')
            return
        if now >= run['deadline']:
            self._return_rviz_to_ps4(run, 'blocked', f'Timed out: {run["reason"]}')
            return
        try:
            self._prepare_rviz_mission(run, now, drive)
        except Exception as exc:
            self._return_rviz_to_ps4(run, 'blocked', str(exc))

    def _rviz_bootstrap_sensing_ready(self, run, now):
        with self._lock:
            stationary_since = self._stationary_since_ros_ns
            if stationary_since is None or not self._teleop.gate.is_fresh(
                'odom', now, self._last_seen,
            ):
                return False
            cutoff = max(stationary_since, run['started_ros_ns'])
            return (self._scan_stamp_ns > cutoff
                    and (self._map_ros_stamp_ns or 0) > cutoff
                    and self._map_base_stamp_ns > cutoff)

    def _prepare_rviz_mission(self, run, now, drive):
        step = run['step']
        if step in {'restore', 'source', 'dispatch', 'arm_request'}:
            future = run['future']
            if not future.done():
                return
            result = future.result()
            error = (result.get('error') if isinstance(result, dict)
                     else None if result.success else result.message)
            if error is not None:
                self._return_rviz_to_ps4(run, 'blocked', error)
                return
            if step == 'dispatch':
                run.update(state='running', reason=None, deadline=now + 5.0)
                completion = run['completion']
                if not completion.done():
                    completion.set_result({})
                return
            run.update(step={'restore': 'sensors', 'source': 'arm',
                             'arm_request': 'auto'}[step], future=None)
            return

        if step == 'sensors':
            with self._lock:
                freshness = dict(self._last_seen)
            if not (
                self._nav2_lifecycle_ready(now) and self._navigate.server_is_ready()
                and self._teleop.gate.is_fresh('odom', now, freshness)
                and self._teleop.gate.is_fresh('map_to_base', now, freshness)
                and now - freshness.get('scan', -math.inf) <= EXPLORATION_SCAN_MAX_AGE
                and now - freshness.get('map', -math.inf) <= EXPLORATION_MAP_MAX_AGE
                and 0 in self._map['data']
            ):
                if (run['kind'] == 'advance' and not run.get('lidar_requested')
                        and (getattr(self, '_lidar_state', None) or {}).get('motor') == 'STOP'):
                    run['lidar_requested'] = True
                    self._handle_command({'type': 'lidar_motor', 'action': 'start'}, Future())
                return
            if (run['kind'] == 'advance' and not self._rviz_bootstrapped
                    and not self._rviz_bootstrap_sensing_ready(run, now)):
                run['reason'] = 'Waiting for a stationary scan, map and pose'
                return
            if self._mode == 'robot':
                if drive is None or not drive['linked']:
                    run['reason'] = 'Waiting for confirmed drive link'
                    return
                future = Future()
                result = self._begin_control_source_switch({'source': 'rviz'}, future)
                if result is not None:
                    future.set_result(result)
                run.update(step='source', future=future, reason='Waiting for RViz source')
                return
            self._change_drive_mode('auto')
            run['step'] = 'kickoff'
            return

        if step == 'arm':
            if (drive is not None and drive['linked'] and drive['control_source'] == 'rviz'
                    and self._runtime_mode_motion_settled(now)
                    and self._drive_control.service_is_ready()):
                run.update(step='arm_request', reason='Waiting for armed drive',
                           future=self._drive_control.call_async(SetBool.Request(data=True)))
            return
        if step == 'auto':
            if drive is None or not drive['linked'] or drive['control_source'] != 'rviz':
                raise RuntimeError('RViz drive source lost while arming')
            if drive['armed']:
                self._change_drive_mode('auto')
                if drive['auto_locked'] and drive['stop_reason'] == 'none':
                    run['step'] = 'kickoff'
            return
        if step == 'kickoff':
            kind = run['kind']
            if self._mode == 'robot' and (
                drive is None or not drive['linked'] or not drive['armed'] or not drive['auto_locked']
                or drive['control_source'] != 'rviz' or drive['stop_reason'] != 'none'
            ):
                raise RuntimeError('Auto authority changed before mission dispatch')
            if kind == 'refresh' and self._rviz_coverage is None:
                grid = self._exploration_grid()
                if grid is None:
                    raise RuntimeError('A working SLAM map is required')
                self._rviz_coverage = MappingCoverage(grid)
            legacy = {'refresh': 'start_exploration', 'advance': 'start_exploration',
                      'goal': 'navigate_goal', 'home': 'return_home'}[kind]
            request = {'type': legacy, 'requestId': run['command']['requestId']}
            if kind == 'goal':
                request.update({key: run['command'][key] for key in ('x', 'y', 'yaw')})
            future = Future()
            run['dispatching'] = True
            try:
                result = self._handle_command(request, future)
            finally:
                run.pop('dispatching', None)
            if result is not None and not future.done():
                future.set_result(result)
            run.update(step='dispatch', future=future, reason='Waiting for mission acceptance')

    def _on_exploration_home_set(
        self, future: Any, completion: Future[dict[str, Any]],
        start_pose: dict[str, float],
    ) -> None:
        if getattr(self, '_exploration_home_completion', None) is not completion:
            return
        self._exploration_home_pending = False
        self._exploration_home_completion = None
        try:
            response = future.result()
        except Exception as exc:
            result = {'error': f'could not record the Auto Mapping Home pose: {exc}'}
        else:
            if response.success and getattr(self, '_rviz_working_map_reset', False):
                self._home_requires_revalidation = False
            result = (
                {'error': response.message or 'could not record the Auto Mapping Home pose'}
                if not response.success else self._start_exploration_session(start_pose)
            )
        if not completion.done():
            completion.set_result(result)

    def _start_exploration_session(
        self, start_pose: dict[str, float], *, progress=None,
    ) -> dict[str, Any]:
        now = time.monotonic()
        readiness_error = self._exploration_readiness_error(now, for_start=True)
        if readiness_error is not None:
            return {'error': readiness_error}
        self._exploration_session_counter += 1
        if not self._exploration.start(
            session_id=self._exploration_session_counter,
            now=now,
            map_receipt=self._map_receipt,
            progress=progress,
        ):
            return {'error': 'an exploration session is already active'}
        self._exploration_home_pose = dict(start_pose)
        self._exploration_remaining_frontiers = None
        self._exploration_map_save_status = 'not_requested'
        self._exploration_map_save_message = None
        self._exploration_map_save_session_id = self._exploration.session_id
        self._exploration_return_home_status = 'not_requested'
        self._exploration_return_home_message = None
        self._exploration_return_home_session_id = self._exploration.session_id
        self._exploration_return_home_canceled = False
        return {}

    def _runtime_mode_command_error(self, kind: str) -> str | None:
        if not getattr(self, '_runtime_mode_enabled', False):
            return None
        if getattr(self, '_runtime_mode_status', 'fault') == 'ready':
            return None
        if kind in {
            'soft_stop', '_disconnect_stop', 'drive_disarm', 'switch_map_mode',
            'cancel_navigation', 'cancel_exploration', 'cancel_return_home',
            '_operator_release',
        }:
            return None
        reason = getattr(self, '_runtime_mode_reason', None)
        return 'runtime topology is not ready' + (f': {reason}' if reason else '')

    def _new_runtime_mode_transition(
        self,
        mode: str,
        *,
        startup: bool = False,
        completion: Future[dict[str, Any]] | None = None,
        map_path: str = '',
        initial_pose: tuple[float, float, float] | None = None,
    ) -> dict[str, Any]:
        now = time.monotonic()
        return {
            'mode': mode,
            'startup': startup,
            'completion': completion,
            'map_path': map_path,
            'initial_pose': initial_pose,
            'stage': 'stopping',
            'stage_started_at': now,
            'stop_deadline': now + RUNTIME_MODE_STOP_TIMEOUT_S,
            'stop_started': False,
            'disarm_future': None,
            'disarm_attempt_at': -math.inf,
            'disarm_requested_at': None,
            'disarm_deadline': now + RUNTIME_MODE_DISARM_TIMEOUT_S,
            'disarm_completed': False,
            'worker': None,
            'readiness_started_at': None,
            'baseline': None,
            'failure': None,
        }

    def _switch_runtime_mode(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        if (
            not getattr(self, '_runtime_mode_enabled', False)
            or getattr(self, '_runtime_mode_supervisor', None) is None
        ):
            return {
                'error': 'runtime mode switching is unavailable; '
                'start the Control Center topology',
            }
        if getattr(self, '_runtime_mode_transition', None) is not None:
            return {'error': 'a runtime mode transition is already in progress'}
        status = getattr(self, '_runtime_mode_status', 'fault')
        if status not in {'ready', 'fault'}:
            return self._runtime_mode_command_error('switch_map_mode') or {
                'error': 'runtime topology is not ready',
            }
        target = command.get('mode')
        if target not in {'mapping', 'localization'}:
            return {'error': 'mode must be mapping or localization'}
        current = self._map_mode_name()
        reset_extension = bool(
            getattr(self, '_map_extend_lockout', False) and target == 'mapping'
        )
        if status == 'ready' and current == target and not reset_extension:
            return {}
        if (
            status == 'ready'
            and current not in {'mapping', 'localization'}
            and not reset_extension
        ):
            return {'error': 'cannot switch while map-to-odom authority is unknown'}
        if getattr(self, '_map_extend_lockout', False) and not reset_extension:
            return {'error': 'restart Mapping to clear the uncertain extension state'}
        if any((
            getattr(self, '_map_load_pending', None) is not None,
            getattr(self, '_map_preview_pending', None) is not None,
            getattr(self, '_map_extend_pending', None) is not None,
            getattr(self, '_operator_release_completion', None) is not None
            and not self._operator_release_completion.done(),
        )):
            return {'error': 'finish map operations and operator handoff before switching modes'}
        map_save = getattr(self, '_map_save_pending', None)
        if map_save is not None and not map_save[1].done():
            return {'error': 'wait for the map save to finish before switching modes'}

        map_path = ''
        initial_pose = None
        if target == 'localization':
            selected_name = command.get('name')
            selected_id = command.get('map_id')
            if (
                self._map_preview_status != 'ready'
                or selected_name != self._map_preview_loaded_name
                or selected_id != (self._map_preview_map_id or '')
            ):
                return {'error': 'preview the selected map before switching to Localization'}
            map_path = resolve_saved_map(self._maps_directory, selected_name)
            bundle = resolve_saved_map_bundle(self._maps_directory, selected_name)
            if map_path is None or bundle is None:
                return {'error': 'selected map bundle is no longer valid; preview it again'}
            if bundle['map_id'] != selected_id:
                return {
                    'error': 'saved map changed after preview; '
                    'preview it again before switching',
                }
            pose_error = self._map_extend_pose_error(command)
            if pose_error is not None:
                return {'error': pose_error}
            initial_pose = (float(command['x']), float(command['y']), float(command['yaw']))
        if not completion.set_running_or_notify_cancel():
            return {'error': 'mode switch request was canceled'}

        self._runtime_mode_status = 'stopping'
        self._runtime_mode_reason = 'stopping motion and disarming before topology change'
        self._runtime_mode_transition = self._new_runtime_mode_transition(
            target,
            startup=False,
            completion=completion,
            map_path=str(map_path) if map_path else '',
            initial_pose=initial_pose,
        )
        self._runtime_mode_transition['clear_extend_lockout_on_ready'] = reset_extension
        return None

    def _supervise_runtime_mode_transition(self, now: float) -> None:
        supervisor = getattr(self, '_runtime_mode_supervisor', None)
        if supervisor is None:
            return
        transition = getattr(self, '_runtime_mode_transition', None)
        if transition is None:
            state = supervisor.snapshot()
            if state['state'] == 'fault' and self._runtime_mode_status == 'ready':
                self._runtime_mode_status = 'fault'
                self._runtime_mode_reason = state['reason'] or 'runtime topology failed'
                self._trip_runtime_mode_fault(self._runtime_mode_reason)
            return

        stage = transition['stage']
        if stage == 'stopping':
            if not transition['stop_started']:
                transition['stop_started'] = True
                self._begin_runtime_mode_stop(transition)
            if self._mode == 'robot':
                disarm_error = self._runtime_mode_disarm_status(transition, now)
                if disarm_error is not None:
                    self._fail_runtime_mode_transition(transition, disarm_error)
                    return
                disarmed = transition['disarm_completed'] and self._robot_disarmed_fresh(
                    transition, now,
                )
            else:
                disarmed = True
            if disarmed and self._runtime_mode_motion_settled(now):
                transition['stage'] = 'launching'
                transition['stage_started_at'] = now
                self._runtime_mode_reason = f'starting {transition["mode"]} topology'
                self._start_runtime_topology_worker(transition, 'launch')
                return
            if now >= transition['stop_deadline']:
                self._fail_runtime_mode_transition(
                    transition,
                    'navigation stop, goal cancellation, or drive disarm did not settle',
                )
            return

        worker = transition.get('worker')
        if worker is None and stage == 'ready':
            outcome = {}
        elif worker is None or not worker.done():
            if (
                stage == 'ready'
                and transition['readiness_started_at'] is not None
                and now - transition['readiness_started_at']
                > self._runtime_topology_readiness_timeout
            ):
                self._fail_runtime_mode_transition(
                    transition, 'runtime topology readiness timed out', cleanup=True,
                )
            return
        else:
            try:
                outcome = worker.result()
            except Exception as exc:
                outcome = {'error': str(exc)}
        if stage == 'launching':
            if outcome.get('error'):
                message = 'failed to start {} topology: {}'.format(
                    transition['mode'], outcome['error'],
                )
                self._fail_runtime_mode_transition(
                    transition, message,
                )
                return
            transition['baseline'] = self._runtime_mode_sensor_baseline()
            transition['readiness_started_at'] = now
            transition['stage'] = 'ready'
            transition['worker'] = None
            self._runtime_mode_status = 'starting'
            self._runtime_mode_reason = f'verifying {transition["mode"]} topology readiness'
            return
        if stage == 'cleanup':
            if outcome.get('error'):
                transition['failure'] += f'; cleanup failed: {outcome["error"]}'
            self._finish_runtime_mode_transition(transition, transition['failure'])
            return
        if stage == 'ready':
            state = supervisor.snapshot()
            if state['state'] != 'starting' or state['mode'] != transition['mode']:
                reason = state['reason'] or 'runtime topology exited before readiness'
                self._fail_runtime_mode_transition(
                    transition, reason, cleanup=True,
                )
                return
            if outcome.get('error'):
                self._fail_runtime_mode_transition(
                    transition, f'runtime topology exited: {outcome["error"]}', cleanup=True,
                )
                return
            error = self._runtime_mode_readiness_error(transition, now)
            if error is not None:
                self._runtime_mode_reason = error
                if (
                    transition['readiness_started_at'] is not None
                    and now - transition['readiness_started_at']
                    > self._runtime_topology_readiness_timeout
                ):
                    self._fail_runtime_mode_transition(
                        transition, f'runtime topology readiness timed out: {error}', cleanup=True,
                    )
                return
            if not supervisor.mark_ready(transition['mode']):
                self._fail_runtime_mode_transition(
                    transition, 'runtime topology changed before readiness was confirmed',
                    cleanup=True,
                )
                return
            self._runtime_mode_current = transition['mode']
            self._runtime_mode_status = 'ready'
            self._runtime_mode_reason = None
            if transition.get('clear_extend_lockout_on_ready'):
                self._map_extend_lockout = False
            self._finish_runtime_mode_transition(transition, None)

    def _begin_runtime_mode_stop(self, transition: dict[str, Any]) -> None:
        self._cancel_auto_return_home('runtime mode transition')
        self._invalidate_exploration('runtime mode transition')
        self._mode_canceled_goals.update(self._motion_pending)
        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._drive_auto_publisher.publish(Bool(data=False))
        if self.drive_mode != 'manual':
            self._change_drive_mode('manual')
        elif self._mode == 'robot':
            self._stop_robot_motion()
        if self._goal_handle is not None and self._navigation.state == 'active':
            self._handle_command(
                {'type': 'cancel_navigation', 'requestId': 'runtime-mode'}, Future(),
            )
        if self._mode == 'robot':
            transition['disarm_attempt_at'] = -math.inf

    def _runtime_mode_disarm_status(
        self,
        transition: dict[str, Any],
        now: float,
    ) -> str | None:
        future = transition['disarm_future']
        if future is not None and future.done():
            try:
                response = future.result()
                if not response.success:
                    return response.message or 'drive disarm request failed'
                transition['disarm_completed'] = True
            except Exception as exc:
                return f'drive disarm request failed: {exc}'
            transition['disarm_future'] = None
        if transition['disarm_completed']:
            return None
        if now - transition['disarm_attempt_at'] < 0.5:
            return None
        if now >= transition['disarm_deadline']:
            return 'drive disarm service did not become ready'
        client = getattr(self, '_drive_control', None)
        if client is None or not client.service_is_ready():
            return None
        try:
            transition['disarm_attempt_at'] = now
            transition['disarm_requested_at'] = now
            transition['disarm_future'] = client.call_async(SetBool.Request(data=False))
        except Exception as exc:
            return f'drive disarm request failed: {exc}'
        return None

    def _robot_disarmed_fresh(self, transition: dict[str, Any], now: float) -> bool:
        drive = self._drive_state.message(now)['payload']
        with self._lock:
            drive_seen = self._last_seen.get('drive_state', -math.inf)
        requested_at = transition['disarm_requested_at']
        return (
            drive is not None
            and drive['linked']
            and not drive['armed']
            and requested_at is not None
            and drive_seen >= requested_at
            and now - drive_seen <= ROBOT_ROS_MAX_AGE
        )

    def _runtime_mode_motion_settled(self, now: float) -> bool:
        if self._stop_needed:
            self._request_navigation_stop()
            return False
        if (
            self._navigation.state in {'pending', 'active', 'canceling'}
            or self._goal_handle is not None
            or self._motion_pending
            or self._return_start is not None
        ):
            if self._mode == 'robot':
                self._request_navigation_stop()
            return False
        if self._mode == 'robot' and self._drive_state.returning_home(now):
            return False
        return True

    def _runtime_mode_sensor_baseline(self) -> dict[str, Any]:
        with self._lock:
            freshness = dict(self._last_seen)
            return {
                'map_receipt': self._map_receipt,
                'map_stamp_ns': self._map_ros_stamp_ns,
                'scan_receipt': self._scan_receipt,
                'map_base_stamp_ns': self._map_base_stamp_ns,
                'odom_at': freshness.get('odom', -math.inf),
            }

    def _runtime_mode_readiness_error(
        self,
        transition: dict[str, Any],
        now: float,
    ) -> str | None:
        mode = transition['mode']
        if self._map_mode_name() != mode:
            return f'{mode} is not the sole map-to-odom authority'
        baseline = transition['baseline'] or {}
        with self._lock:
            freshness = dict(self._last_seen)
            map_stamp_ns = self._map_ros_stamp_ns
            map_base_stamp_ns = self._map_base_stamp_ns
            map_receipt = self._map_receipt
            scan_receipt = self._scan_receipt
        if map_receipt <= baseline.get('map_receipt', -1) or map_stamp_ns is None:
            return 'waiting for a fresh map from the new topology'
        if (
            baseline.get('map_stamp_ns') is not None
            and map_stamp_ns <= baseline['map_stamp_ns']
        ):
            return 'waiting for the new topology map timestamp'
        if now - freshness.get('map', -math.inf) > EXPLORATION_MAP_MAX_AGE:
            return 'new topology map is stale'
        ros_now_ns = self.get_clock().now().nanoseconds
        if (
            map_stamp_ns <= 0
            or ros_now_ns - map_stamp_ns < -EXPLORATION_CLOCK_FUTURE_TOLERANCE_NS
            or ros_now_ns - map_stamp_ns > EXPLORATION_MAP_MAX_AGE * 1_000_000_000
        ):
            return 'new topology map timestamp is invalid or stale'
        if scan_receipt <= baseline.get('scan_receipt', -1):
            return 'waiting for a fresh LiDAR observation'
        if now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE:
            return 'LiDAR observation is stale'
        if freshness.get('odom', -math.inf) <= baseline.get('odom_at', -math.inf):
            return 'waiting for fresh odometry'
        if now - freshness.get('odom', -math.inf) > ROBOT_ROS_MAX_AGE:
            return 'odometry is stale'
        if (
            map_base_stamp_ns <= baseline.get('map_base_stamp_ns', -1)
            or now - freshness.get('map_to_base', -math.inf) > ROBOT_ROS_MAX_AGE
        ):
            return 'waiting for a fresh map-to-base transform'
        if mode == 'localization' and not self._localization_active:
            return 'AMCL is not active'
        if mode == 'mapping' and not self._save_map_client.service_is_ready():
            return 'SLAM Toolbox map services are unavailable'
        if not self._navigate.server_is_ready():
            return 'Nav2 navigate_to_pose action is unavailable'
        inactive = self._nav2_lifecycle_unready(now)
        if inactive:
            return 'Nav2 lifecycle servers are not active: ' + ', '.join(inactive)
        if self._mode == 'simulation':
            if not self._controller_active or now - freshness.get('controller', -math.inf) > 1.0:
                return 'drive controller is not active'
        elif not self._robot_disarmed_fresh(transition, now):
            return 'waiting for a fresh linked and disarmed robot drive state'
        return None

    def _trip_runtime_mode_fault(self, reason: str) -> None:
        self._cancel_auto_return_home(reason)
        self._invalidate_exploration(reason)
        self._teleop.watchdog.stop(force=True)
        self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        self._drive_auto_publisher.publish(Bool(data=False))
        if self.drive_mode != 'manual':
            self._change_drive_mode('manual')
        elif self._mode == 'robot':
            self._stop_robot_motion()
        elif self._goal_handle is not None and self._navigation.state == 'active':
            self._handle_command(
                {'type': 'cancel_navigation', 'requestId': 'runtime-fault'}, Future(),
            )
        if self._mode == 'robot':
            client = getattr(self, '_drive_control', None)
            if client is not None and client.service_is_ready():
                try:
                    client.call_async(SetBool.Request(data=False))
                except Exception as exc:
                    self.get_logger().error(
                        f'Could not disarm after runtime topology fault: {exc}'
                    )

    def _start_runtime_topology_worker(
        self,
        transition: dict[str, Any],
        action: str,
    ) -> None:
        outcome: Future[dict[str, Any]] = Future()
        transition['worker'] = outcome

        def run() -> None:
            try:
                if action == 'cleanup':
                    self._runtime_mode_supervisor.stop()
                elif transition['startup']:
                    self._runtime_mode_supervisor.start(transition['mode'])
                else:
                    self._runtime_mode_supervisor.switch(
                        transition['mode'],
                        map_path=transition['map_path'],
                        initial_pose=transition['initial_pose'],
                    )
            except Exception as exc:
                outcome.set_result({'error': str(exc)})
            else:
                outcome.set_result({})

        try:
            threading.Thread(target=run, daemon=True).start()
        except RuntimeError as exc:
            outcome.set_result({'error': str(exc)})

    def _fail_runtime_mode_transition(
        self,
        transition: dict[str, Any],
        error: str,
        *,
        cleanup: bool = False,
    ) -> None:
        if transition is not self._runtime_mode_transition:
            return
        self._runtime_mode_status = 'fault'
        self._runtime_mode_reason = error
        completion = transition.get('completion')
        if cleanup and transition['stage'] != 'cleanup':
            transition['failure'] = error
            transition['stage'] = 'cleanup'
            self._start_runtime_topology_worker(transition, 'cleanup')
            return
        self._finish_runtime_mode_transition(transition, error)

    def _finish_runtime_mode_transition(
        self,
        transition: dict[str, Any],
        error: str | None,
    ) -> None:
        if transition is not self._runtime_mode_transition:
            return
        self._runtime_mode_transition = None
        completion = transition.get('completion')
        if completion is not None and not completion.done():
            completion.set_result({'error': error} if error else {})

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
        if (
            getattr(self, '_runtime_mode_enabled', False)
            and getattr(self, '_runtime_mode_current', None) != 'mapping'
        ):
            return 'Auto Mapping is available only in Mapping mode'
        if self.drive_mode != 'auto':
            return 'Auto mode is required'
        if not self._operator_present(now):
            return 'an operator must remain connected'
        if self._stop_needed:
            return 'waiting for navigation to stop'
        if self._return_start is not None:
            return 'return home is in progress'
        if not self._navigate.server_is_ready():
            return 'Nav2 navigate_to_pose action is unavailable'
        if for_start and self._navigation.state in {'pending', 'active', 'canceling'}:
            return 'another navigation goal is in progress'
        if (for_start and self._mode == 'robot' and self._home_requires_revalidation
                and not (getattr(self, '_rviz_working_map_reset', False)
                         and (getattr(self, '_rviz_autonomy', None) or {}).get('kind')
                         in {'refresh', 'advance'})):
            return 'set Home again after restoring the map before Auto Mapping'
        inactive_nav2_servers = self._nav2_lifecycle_unready(now)
        if inactive_nav2_servers:
            return (
                'Nav2 lifecycle servers are not active: '
                + ', '.join(inactive_nav2_servers)
            )

        with self._lock:
            freshness = dict(self._last_seen)
            map_snapshot = dict(self._map)
            map_stamp_ns = self._map_ros_stamp_ns
        if not self._teleop.gate.is_fresh('odom', now, freshness):
            return 'odometry is stale'
        if not self._teleop.gate.is_fresh('map_to_base', now, freshness):
            return 'map to base transform is stale'
        if now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE:
            rejection = getattr(self, '_last_scan_rejection', None)
            if rejection:
                return f'LiDAR scan is stale ({rejection})'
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

    def _nav2_lifecycle_unready(self, now: float) -> list[str]:
        if not self._nav2_lifecycle_clients:
            return list(EXPLORATION_NAV2_LIFECYCLE_NODES)
        return [
            name for name in EXPLORATION_NAV2_LIFECYCLE_NODES
            if self._nav2_lifecycle_states.get(name) is not True
            or now - self._nav2_lifecycle_updated_at.get(name, -math.inf) > 1.0
        ]

    def _nav2_lifecycle_ready(self, now: float) -> bool:
        return not self._nav2_lifecycle_unready(now)

    def _invalidate_exploration(
        self,
        reason: str,
        *,
        terminal_state: str = 'stopped',
    ) -> None:
        self._cancel_pending_exploration_start(reason)
        exploration = getattr(self, '_exploration', None)
        mission = getattr(self, '_mission', None)
        if mission is not None and mission.source == 'exploration':
            held_goal_id = getattr(exploration, 'current_goal_id', None)
            if (
                held_goal_id is not None
                and held_goal_id == mission.mission_id
                and self._navigation.state not in {'pending', 'active', 'canceling'}
            ):
                if exploration.cancel_held_goal(
                    held_goal_id,
                    reason,
                    terminal_state=(
                        'blocked' if terminal_state == 'blocked' else 'stopped'
                    ),
                ):
                    self._invalidate_mission('cancel', terminal_state='canceled')
                    return
            self._invalidate_mission('cancel', terminal_state='canceled')
        if exploration is not None and exploration.stop(
            reason, terminal_state=terminal_state,
        ):
            self._request_exploration_goal_cancel()

    def _cancel_pending_exploration_start(self, reason: str) -> None:
        if not getattr(self, '_exploration_home_pending', False):
            return
        self._exploration_home_pending = False
        completion = getattr(self, '_exploration_home_completion', None)
        self._exploration_home_completion = None
        if completion is not None and not completion.done():
            completion.set_result({
                'error': f'Auto Mapping start was canceled: {reason}',
            })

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
        robot_xy = (self._pose['x'], self._pose['y'])
        managed = getattr(self, '_rviz_autonomy', None)
        if managed is not None and managed['state'] in {'preparing', 'running'} and (
            managed['kind'] == 'refresh' and self._rviz_coverage is not None
        ):
            with self._lock:
                scan = self._coverage_scan
                receipt = self._scan_receipt
            if scan is not None and receipt > self._rviz_coverage_scan_receipt:
                self._rviz_coverage.observe_scan(grid, *scan)
                self._rviz_coverage_scan_receipt = receipt
            selection = self._rviz_coverage.select(
                grid, robot_xy, self._explore_clearance_m, run.attempted_xy,
            )
            self._exploration_remaining_frontiers = selection.remaining_cells
            if selection.outcome == 'complete':
                run.complete('All reachable map coverage was observed')
                return
            if selection.outcome == 'partial':
                run.block(f'Partial coverage: {selection.remaining_cells} cells remain')
                return
        elif managed is not None and managed['state'] in {'preparing', 'running'} and (
            managed['kind'] == 'advance' and not self._rviz_bootstrapped
        ):
            if not self._rviz_bootstrap_sensing_ready(managed, now):
                run.block('A fresh stationary scan, map and pose are required')
                return
            selection = select_bootstrap_viewpoint(
                grid, robot_xy, self._explore_clearance_m, robot_yaw=self._pose['yaw'],
                start_footprint=getattr(self, '_explore_start_footprint', None),
            )
            if selection.viewpoint is None:
                run.block('Stationary scans did not establish a safe first route')
                return
            point = selection.viewpoint
            if any(math.dist(xy, (point.x, point.y)) <= 0.01 for xy in run.attempted_xy):
                run.block('The safe first route did not complete')
                return
        else:
            selection = select_viewpoint(
                grid, robot_xy, self._explore_clearance_m, run.attempted_xy,
                robot_yaw=self._pose['yaw'],
                start_footprint=getattr(self, '_explore_start_footprint', None),
            )
        if selection.outcome == 'no_frontier':
            self._exploration_remaining_frontiers = 0
            self._complete_exploration()
            return
        self._exploration_remaining_frontiers = getattr(
            selection, 'remaining_frontiers', getattr(selection, 'remaining_cells', None),
        )
        if selection.viewpoint is None:
            reason = {
                'unsafe_start': 'Manual mapping required before Auto Mapping',
                'blocked': 'Manual mapping required before Auto Mapping',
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
            run.goal_response(
                goal_id,
                accepted=False,
                now=time.monotonic(),
                map_receipt=self._map_receipt,
            )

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
        goal.planner_id = 'ExploreGridBased'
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
        if getattr(self, '_home_requires_revalidation', False):
            return 'set Home again after loading a different map', None
        if (
            self._exploration.session_id != session_id
            or self._exploration.state != 'completed'
            or self._exploration_return_home_canceled
        ):
            return 'exploration or Return Home was canceled', None
        now = time.monotonic()
        if self._mode not in {'robot', 'simulation'} or not self._operator_present(now):
            return 'an active operator session is required', None
        readiness_error = self._exploration_readiness_error(now, for_start=True)
        if readiness_error is not None:
            return readiness_error, None
        if self._mode == 'robot':
            drive = self._drive_state.message(now)['payload']
            if (
                drive is None or not drive['linked'] or not drive['armed']
                or not drive['auto_locked'] or drive['stop_reason'] != 'none'
                or drive['returning_home']
            ):
                return 'robot drive is not linked, armed and Auto locked', None
            home = drive['home']
            client = getattr(self, '_home_services', {}).get(
                'prepare_managed_return_home',
            )
            if client is None or not client.service_is_ready():
                return 'managed Return Home service is unavailable', None
        else:
            home = getattr(self, '_exploration_home_pose', None)
        if (
            not isinstance(home, dict) or set(home) != {'x', 'y', 'yaw'}
            or not all(
                isinstance(home[name], (int, float))
                and math.isfinite(home[name]) for name in ('x', 'y', 'yaw')
            )
        ):
            return 'no fresh Home pose is available', None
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
            'requesting', 'safe Home path found; starting managed Return Home', session_id,
        )
        if self._mode == 'robot':
            client = self._home_services['prepare_managed_return_home']
            self._exploration_return_home_preparing = True
            response = self._request_service(
                client, Trigger.Request(), completion, starts_return=True,
            )
            if response is not None:
                self._exploration_return_home_preparing = False
                self._set_auto_return_home_status('failed', response['error'], session_id)
                return
            completion.add_done_callback(
                lambda result: self._on_auto_return_home_requested(result, session_id)
            )
        else:
            completion.set_result({})
            self._on_auto_return_home_requested(completion, session_id)

    def _on_auto_return_home_requested(
        self, future: Future[dict[str, Any]], session_id: int,
    ) -> None:
        self._exploration_return_home_preparing = False
        if (
            session_id != self._exploration_return_home_session_id
            or self._exploration_return_home_canceled
        ):
            self._cancel_managed_return_home()
            return
        try:
            result = future.result()
        except Exception as exc:
            result = {'error': f'Return Home request failed: {exc}'}
        if result.get('error'):
            self._set_auto_return_home_status('failed', result['error'], session_id)
        else:
            home = self._exploration_return_home_target
            if home is None:
                self._set_auto_return_home_status(
                    'failed', 'validated Home target is unavailable', session_id,
                )
                return
            response = self._send_navigation_goal(
                {
                    'type': 'navigate_goal',
                    'requestId': f'auto-return-home-{session_id}',
                    **home,
                },
                Future(),
                behavior_tree=self._return_home_behavior_tree,
                mission_source='return_home',
            )
            if response is not None:
                self._cancel_managed_return_home()
                self._set_auto_return_home_status(
                    'failed', response.get('error', 'Return Home goal was rejected'),
                    session_id,
                )
                return
            self._set_auto_return_home_status(
                'running', 'managed Return Home mission is running', session_id,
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
        error, home = self._auto_return_home_preflight(session_id)
        if error is not None:
            self._cancel_auto_return_home(error)
            return
        target = self._exploration_return_home_target
        if (
            target is None
            or any(abs(home[name] - target[name]) > 1e-6 for name in target)
        ):
            self._cancel_auto_return_home('Home pose changed during the path check')

    def _cancel_auto_return_home(self, reason: str) -> None:
        if not getattr(self, '_explore_return_home_on_complete', False):
            return
        if self._exploration_return_home_status not in {
            'checking', 'planning', 'requesting', 'running',
        }:
            return
        self._exploration_return_home_canceled = True
        handle = self._exploration_return_home_plan_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        mission = getattr(self, '_mission', None)
        if mission is not None and mission.source == 'return_home' and mission.state in {
            'planning', 'navigating', 'waiting_for_obstacle',
            'verifying_clearance', 'resuming', 'paused',
        }:
            self._invalidate_mission('cancel', terminal_state='canceled')
            self._request_mission_goal_cancel(force=True)
        self._set_auto_return_home_status(
            'skipped', reason, self._exploration_return_home_session_id,
        )

    def _cancel_managed_return_home(self) -> None:
        if self._mode != 'robot':
            return
        client = getattr(self, '_home_services', {}).get('cancel_return_home')
        if client is None or not client.service_is_ready():
            return
        try:
            client.call_async(Trigger.Request())
        except Exception as exc:
            self.get_logger().warning(f'Could not cancel managed Return Home: {exc}')

    def _request_service(
        self, client: Any, request: Any, completion: Future[dict[str, Any]],
        starts_return: bool = False,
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
            if starts_return:
                self._return_start = response
                self._motion_pending.add(response)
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

    def _on_set_home_completed(self, completion: Future[dict[str, Any]]) -> None:
        try:
            result = completion.result()
        except Exception:
            return
        if not result.get('error'):
            self._home_requires_revalidation = False
            self._map_catalog_cache_at = -math.inf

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

    def _load_saved_map(
        self, name: str, completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        now = time.monotonic()
        error = self._map_operation_error(now)
        if error is not None:
            return {'error': error}
        map_path = resolve_saved_map(self._maps_directory, name)
        if map_path is None:
            return {'error': 'selected map is not a regular YAML file in the saved maps folder'}
        client = self._map_load_client
        if client is None or not client.service_is_ready():
            return {'error': 'map_server/load_map is unavailable; start Localization mode'}
        if not completion.set_running_or_notify_cancel():
            return {'error': 'map load request was canceled'}
        pending = {
            'name': map_path.name,
            'started_at': now,
            'start_receipt': self._map_receipt,
            'expected': None,
            'completion': completion,
            'future': None,
        }
        self._map_load_pending = pending
        self._map_load_status = 'loading'
        self._map_load_message = f'Loading {map_path.name}; waiting for the matching /map update'
        self._map_catalog_cache_at = -math.inf
        request = LoadMap.Request()
        request.map_url = str(map_path)
        try:
            future = client.call_async(request)
        except Exception as exc:
            self._finish_map_load(pending, f'failed to request map load: {exc}')
            return None
        pending['future'] = future
        future.add_done_callback(
            lambda response: self._on_map_load_service_result(response, pending)
        )
        return None

    def _on_map_load_service_result(self, future: Any, pending: dict[str, Any]) -> None:
        if pending is not self._map_load_pending:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._finish_map_load(pending, f'map_server/load_map failed: {exc}')
            return
        if response.result != LoadMap.Response.RESULT_SUCCESS:
            self._finish_map_load(
                pending, f'map_server/load_map rejected the file ({response.result})',
            )
            return
        # A successful service response may have changed the active map even if
        # the matching transient-local /map update is delayed or lost. Keep the
        # previous Home invalid in either case.
        self._home_requires_revalidation = True
        self._map_load_completed_at = time.monotonic()
        self._initial_pose_after_map_at = None
        self._loaded_map_name = None
        self._exploration_home_pose = None
        try:
            expected = occupancy_grid_payload(response.map)
        except (AttributeError, TypeError, ValueError) as exc:
            self._finish_map_load(pending, f'map_server returned invalid map metadata: {exc}')
            return
        expected['data'] = tuple(expected['data'])
        pending['expected'] = expected
        with self._lock:
            current_map = dict(self._map)
            receipt = self._map_receipt
        self._maybe_finish_map_load(current_map, receipt)

    def _maybe_finish_map_load(self, payload: dict[str, Any], receipt: int) -> None:
        pending = self._map_load_pending
        if (
            pending is None or pending['expected'] is None
            or receipt <= pending['start_receipt']
            or payload != pending['expected']
        ):
            return
        self._loaded_map_name = pending['name']
        self._finish_map_load(pending, None)

    def _finish_map_load(
        self, pending: dict[str, Any], error: str | None,
    ) -> None:
        if pending is not self._map_load_pending:
            return
        self._map_load_pending = None
        self._map_load_status = 'failed' if error else 'loaded'
        self._map_load_message = error or f'Loaded {pending["name"]}; set an initial pose before navigation'
        self._map_catalog_cache_at = -math.inf
        completion = pending['completion']
        if not completion.done():
            completion.set_result({'error': error} if error else {})

    def _supervise_map_load(self, now: float) -> None:
        pending = self._map_load_pending
        if pending is None or now - pending['started_at'] <= MAP_LOAD_TIMEOUT_S:
            return
        self._finish_map_load(
            pending,
            'map load timed out waiting for map_server or a matching /map update',
        )
        future = pending['future']
        if future is not None and not future.done():
            try:
                future.cancel()
            except Exception:
                pass

    def _set_initial_pose(self, command: dict[str, Any]) -> dict[str, Any]:
        now = time.monotonic()
        error = self._map_operation_error(now)
        if error is not None:
            return {'error': error}
        if self._home_requires_revalidation and self._loaded_map_name is None:
            return {
                'error': 'confirm the loaded map update before setting the initial pose',
            }
        with self._lock:
            freshness = dict(self._last_seen)
            map_stamp_ns = self._map_ros_stamp_ns
        if now - freshness.get('map', -math.inf) >= EXPLORATION_MAP_MAX_AGE:
            return {'error': 'map is stale; wait for a fresh map before setting the initial pose'}
        if map_stamp_ns is None:
            return {'error': 'map has no valid ROS timestamp'}
        grid = self._exploration_grid()
        if grid is None or not is_valid_viewpoint(
            grid, (command['x'], command['y']), self._explore_clearance_m,
        ):
            return {'error': 'initial pose must lie in known free map with footprint clearance'}
        publisher = self._initial_pose_publisher
        if publisher is None:
            return {'error': 'initial pose publisher is unavailable'}
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = command['x']
        message.pose.pose.position.y = command['y']
        half_yaw = command['yaw'] * 0.5
        message.pose.pose.orientation.z = math.sin(half_yaw)
        message.pose.pose.orientation.w = math.cos(half_yaw)
        covariance = [0.0] * 36
        covariance[0] = command['sigma_x'] ** 2
        covariance[7] = command['sigma_y'] ** 2
        covariance[35] = command['sigma_yaw'] ** 2
        message.pose.covariance = covariance
        publisher.publish(message)
        if self._home_requires_revalidation:
            self._initial_pose_after_map_at = now
        self._map_catalog_cache_at = -math.inf
        return {}

    def _map_preview_error(
        self,
        now: float,
        *,
        pending: dict[str, Any] | None = None,
    ) -> str | None:
        error = self._map_operation_error(
            now, required_mode='mapping', allow_preview_pending=pending,
        )
        if error is not None:
            return error
        client = self._map_preview_client
        if client is None or not client.service_is_ready():
            return 'saved_map_server/load_map is unavailable in Mapping mode'
        return None

    def _preview_saved_map(
        self, command: dict[str, Any], completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        now = time.monotonic()
        error = self._map_preview_error(now)
        if error is not None:
            return {'error': error}
        if not completion.set_running_or_notify_cancel():
            return {'error': 'saved map preview request was canceled'}
        self._teleop.watchdog.stop(force=True)
        if hasattr(self, '_velocity_publisher'):
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        pending = {
            'name': command['name'],
            'started_at': now,
            'start_receipt': None,
            'service_succeeded': False,
            'expected_map': None,
            'map_id': None,
            'graph_node_count': None,
            'graph_node_anchors': None,
            'completion': completion,
            'future': None,
        }
        self._map_preview_pending = pending
        self._map_preview = None
        self._map_preview_loaded_name = None
        self._map_preview_map_id = None
        self._map_preview_graph_node_count = None
        self._map_preview_graph_anchors = None
        self._map_preview_graph_edges = None
        self._map_preview_status = 'verifying'
        self._map_preview_message = f'Verifying {command["name"]} map bundle'
        try:
            threading.Thread(
                target=self._start_map_preview, args=(pending,), daemon=True,
            ).start()
        except RuntimeError as exc:
            self._finish_map_preview(pending, f'failed to start map verification: {exc}')
            return None
        return None

    def _start_map_preview(self, pending: dict[str, Any]) -> None:
        bundle = resolve_saved_map_bundle(self._maps_directory, pending['name'])
        if bundle is None:
            self._finish_map_preview(
                pending,
                'selected map has no verified pose-graph bundle; save it again before extending',
            )
            return
        error = self._map_preview_error(time.monotonic(), pending=pending)
        if error is not None:
            self._finish_map_preview(pending, error)
            return
        path = Path(self._maps_directory).expanduser().resolve() / bundle['files']['yaml']['name']
        request = LoadMap.Request()
        request.map_url = str(path)
        pending['map_id'] = bundle['map_id']
        pending['graph_node_count'] = bundle.get('graph_node_count')
        pending['graph_node_anchors'] = bundle.get('graph_node_anchors')
        pending['graph_edge_anchors'] = bundle.get('graph_edge_anchors')
        try:
            with self._lock:
                pending['start_receipt'] = self._map_preview_receipt
            future = self._map_preview_client.call_async(request)
        except Exception as exc:
            self._finish_map_preview(
                pending, f'failed to call saved_map_server/load_map: {exc}',
            )
            return
        pending['future'] = future
        self._map_preview_status = 'loading'
        self._map_preview_message = f'Loading verified preview for {pending["name"]}'
        future.add_done_callback(
            lambda result: self._on_map_preview_loaded(result, pending)
        )

    def _on_map_preview_loaded(self, future: Any, pending: dict[str, Any]) -> None:
        if pending is not self._map_preview_pending:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._finish_map_preview(pending, f'saved map preview service failed: {exc}')
            return
        if response.result != LoadMap.Response.RESULT_SUCCESS:
            self._finish_map_preview(
                pending, f'saved_map_server rejected the map file ({response.result})',
            )
            return
        if response.map.header.frame_id.lstrip('/') != 'map':
            self._finish_map_preview(
                pending, 'saved map preview was not published in the map frame',
            )
            return
        try:
            expected = occupancy_grid_payload(response.map)
            expected['data'] = tuple(expected['data'])
        except (TypeError, ValueError) as exc:
            self._finish_map_preview(pending, f'saved map preview is invalid: {exc}')
            return
        pending['expected_map'] = expected
        pending['service_succeeded'] = True
        self._maybe_finish_map_preview()

    def _on_saved_map_preview(self, message: OccupancyGrid) -> None:
        if message.header.frame_id.lstrip('/') != 'map':
            return
        try:
            preview = occupancy_grid_payload(message)
            preview['data'] = tuple(preview['data'])
        except (TypeError, ValueError):
            return
        with self._lock:
            self._map_preview = preview
            self._map_preview_receipt += 1
        self._maybe_finish_map_preview()

    def _maybe_finish_map_preview(self) -> None:
        pending = self._map_preview_pending
        if (
            pending is None
            or not pending['service_succeeded']
            or pending['expected_map'] is None
            or self._map_preview_receipt <= pending['start_receipt']
            or self._map_preview != pending['expected_map']
        ):
            return
        self._finish_map_preview(pending, None)

    def _finish_map_preview(
        self, pending: dict[str, Any], error: str | None,
    ) -> None:
        if pending is not self._map_preview_pending:
            return
        self._map_preview_pending = None
        self._map_preview_status = 'failed' if error else 'ready'
        self._map_preview_message = error or f'Preview ready for {pending["name"]}'
        if error is None:
            self._map_preview_loaded_name = pending['name']
            self._map_preview_map_id = pending['map_id']
            self._map_preview_graph_node_count = pending['graph_node_count']
            self._map_preview_graph_anchors = pending['graph_node_anchors']
            self._map_preview_graph_edges = pending['graph_edge_anchors']
        completion = pending['completion']
        if not completion.done():
            completion.set_result({'error': error} if error else {})

    def _supervise_map_preview(self, now: float) -> None:
        pending = self._map_preview_pending
        if pending is None or now - pending['started_at'] <= MAP_LOAD_TIMEOUT_S:
            return
        future = pending['future']
        self._finish_map_preview(
            pending, 'saved map preview timed out; select it again after the map server is ready',
        )
        if future is not None and not future.done():
            try:
                future.cancel()
            except Exception:
                pass

    def _extend_saved_map(
        self, command: dict[str, Any], completion: Future[dict[str, Any]],
    ) -> dict[str, Any] | None:
        now = time.monotonic()
        error = self._map_extend_error(now)
        if error is not None:
            return {'error': error}
        pose_error = self._map_extend_pose_error(command)
        if pose_error is not None:
            return {'error': pose_error}
        if not completion.set_running_or_notify_cancel():
            return {'error': 'map extension request was canceled'}
        self._teleop.watchdog.stop(force=True)
        if hasattr(self, '_velocity_publisher'):
            self._velocity_publisher.publish(self._twist((0.0, 0.0, 0.0)))
        pending = {
            'name': command['name'],
            'command': dict(command),
            'started_at': now,
            'start_receipt': None,
            'start_scan_receipt': None,
            'start_graph_receipt': None,
            'expected_graph_node_count': None,
            'expected_graph_node_anchors': None,
            'graph_identity_verified': False,
            'first_scan_stamp_ns': None,
            'alignment_verified': False,
            'service_succeeded': False,
            'completion': completion,
            'future': None,
        }
        self._map_extend_pending = pending
        self._map_extend_status = 'verifying'
        self._map_extend_message = f'Verifying {command["name"]} pose-graph bundle'
        try:
            threading.Thread(
                target=self._start_map_extend, args=(pending,), daemon=True,
            ).start()
        except RuntimeError as exc:
            self._finish_map_extend(pending, f'failed to start map verification: {exc}')
            return None
        return None

    def _start_map_extend(self, pending: dict[str, Any]) -> None:
        command = pending['command']
        bundle = resolve_saved_map_bundle(self._maps_directory, pending['name'])
        if bundle is None:
            self._finish_map_extend(
                pending,
                'selected map has no verified pose-graph bundle; save it again before extending',
            )
            return
        if bundle['map_id'] != pending['command']['map_id']:
            self._finish_map_extend(
                pending, 'selected map identity changed after preview; preview it again',
            )
            return
        graph_node_count = bundle.get('graph_node_count')
        if type(graph_node_count) is not int or graph_node_count < 2:
            self._finish_map_extend(
                pending,
                'pose graph node count is missing or too small to verify restoration; '
                'save a fresh map after SLAM has added at least two graph nodes',
            )
            return
        graph_node_anchors = bundle.get('graph_node_anchors')
        graph_edge_anchors = bundle.get('graph_edge_anchors')
        if (
            not isinstance(graph_node_anchors, list)
            or len(graph_node_anchors) != graph_node_count
            or not isinstance(graph_edge_anchors, list)
            or not graph_edge_anchors
        ):
            self._finish_map_extend(
                pending,
                'pose graph has no complete node and edge identity; save the map '
                'again from a fresh graph visualization before extending',
            )
            return
        pending['expected_graph_node_count'] = graph_node_count
        pending['expected_graph_node_anchors'] = graph_node_anchors
        pending['expected_graph_edge_anchors'] = graph_edge_anchors
        error = self._map_extend_error(time.monotonic(), pending=pending)
        if error is not None:
            self._finish_map_extend(pending, error)
            return
        yaml_name = bundle['files']['yaml']['name']
        map_path = Path(self._maps_directory).expanduser().resolve() / yaml_name
        client = self._deserialize_map_client
        request = DeserializePoseGraph.Request()
        request.filename = str(map_path.with_suffix(''))
        request.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
        request.initial_pose.x = command['x']
        request.initial_pose.y = command['y']
        request.initial_pose.theta = command['yaw']
        self._map_extend_status = 'extending'
        self._map_extend_message = f'Loading {pending["name"]} into SLAM'
        try:
            with self._lock:
                pending['start_receipt'] = self._map_receipt
                pending['start_scan_receipt'] = self._scan_receipt
                pending['start_graph_receipt'] = self._slam_graph_receipt
                pending['start_slam_pose_stamp_ns'] = self._slam_pose_stamp_ns
                pending['start_map_base_stamp_ns'] = self._map_base_stamp_ns
            future = client.call_async(request)
        except Exception as exc:
            self._finish_map_extend(
                pending, f'failed to call /slam_toolbox/deserialize_map: {exc}',
                uncertain=True,
            )
            return
        pending['future'] = future
        future.add_done_callback(
            lambda result: self._on_map_extended(result, pending)
        )

    def _on_map_extended(self, future: Any, pending: dict[str, Any]) -> None:
        if pending is not self._map_extend_pending:
            return
        try:
            # Jazzy's DeserializePoseGraph response is empty. The service
            # completion alone does not prove that its serialized graph matched.
            future.result()
        except Exception as exc:
            self._finish_map_extend(
                pending, f'/slam_toolbox/deserialize_map failed: {exc}',
                uncertain=True,
            )
            return
        self._home_requires_revalidation = True
        self._initial_pose_after_map_at = None
        self._loaded_map_name = None
        self._exploration_home_pose = None
        pending['service_succeeded'] = True
        with self._lock:
            pending['start_receipt'] = self._map_receipt
            pending['start_scan_receipt'] = self._scan_receipt
            pending['start_graph_receipt'] = self._slam_graph_receipt
            pending['start_slam_pose_stamp_ns'] = self._slam_pose_stamp_ns
            pending['start_map_base_stamp_ns'] = self._map_base_stamp_ns
            pending['first_scan_stamp_ns'] = None
        self._map_extend_message = (
            f'Restoration requested for {pending["name"]}; waiting for a matched fresh scan'
        )
        self._maybe_finish_map_extend(self._map_receipt)

    def _maybe_finish_map_extend(self, receipt: int) -> None:
        pending = self._map_extend_pending
        if (
            pending is None
            or not pending['service_succeeded']
            or pending['alignment_verified']
            or receipt <= pending['start_receipt']
        ):
            return
        now = time.monotonic()
        with self._lock:
            freshness = dict(self._last_seen)
            scan_receipt = self._scan_receipt
            scan_stamp_ns = self._scan_stamp_ns
            first_scan_stamp_ns = pending['first_scan_stamp_ns']
            slam_pose_stamp_ns = self._slam_pose_stamp_ns
            map_base_stamp_ns = self._map_base_stamp_ns
            slam_pose = self._slam_pose
            graph_receipt = self._slam_graph_receipt
            graph_node_count = self._slam_graph_node_count
            graph_nodes = self._slam_graph_nodes
            graph_edges = self._slam_graph_edges
            graph_updated_at = self._slam_graph_updated_at
        if (
            graph_receipt <= pending['start_graph_receipt']
            or graph_node_count is None
            or graph_node_count < pending['expected_graph_node_count']
            or now - graph_updated_at > SLAM_GRAPH_VISUALIZATION_MAX_AGE
        ):
            return
        if not self._slam_graph_anchors_match(
            pending['expected_graph_node_anchors'], graph_nodes,
        ):
            return
        if not self._slam_graph_edges_match(
            pending['expected_graph_edge_anchors'], graph_edges,
        ):
            return
        pending['graph_identity_verified'] = True
        if (
            scan_receipt <= pending['start_scan_receipt']
            or first_scan_stamp_ns is None
            or scan_stamp_ns != first_scan_stamp_ns
            or slam_pose_stamp_ns != first_scan_stamp_ns
            or slam_pose_stamp_ns <= pending['start_slam_pose_stamp_ns']
            or map_base_stamp_ns <= pending['start_map_base_stamp_ns']
            or slam_pose is None
            or now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE
            or not self._teleop.gate.is_fresh('map_to_base', now, freshness)
            or not self._teleop.gate.is_fresh('odom', now, freshness)
        ):
            return
        requested = pending['command']
        position_error = math.hypot(
            slam_pose['x'] - requested['x'], slam_pose['y'] - requested['y'],
        )
        yaw_error = abs(math.atan2(
            math.sin(slam_pose['yaw'] - requested['yaw']),
            math.cos(slam_pose['yaw'] - requested['yaw']),
        ))
        if (
            position_error > SLAM_RESTORE_POSITION_TOLERANCE_M
            or yaw_error > SLAM_RESTORE_YAW_TOLERANCE_RAD
        ):
            self._finish_map_extend(
                pending,
                'SLAM scan did not align with the selected pose; correct the '
                'starting pose and retry',
            )
            return
        grid = self._map_preview_grid()
        if grid is None or not is_valid_viewpoint(
            grid, (slam_pose['x'], slam_pose['y']), self._explore_clearance_m,
        ):
            self._finish_map_extend(
                pending,
                'the first SLAM-aligned pose is outside known free map with '
                'footprint clearance; correct the starting pose and retry',
            )
            return
        pending['alignment_verified'] = True
        pending['verified_pose'] = dict(slam_pose)
        pending['localized_at'] = freshness['map_to_base']
        self._record_map_extend_home(pending)

    def _record_map_extend_home(self, pending: dict[str, Any]) -> None:
        self._loaded_map_name = pending['name']
        self._initial_pose_after_map_at = pending['localized_at']
        if self._mode != 'robot':
            self._exploration_home_pose = dict(pending['verified_pose'])
            self._home_requires_revalidation = False
            self._finish_map_extend(pending, None)
            return
        error = self._map_extend_error(time.monotonic(), pending=pending)
        if error is not None:
            self._finish_map_extend(
                pending, f'pose graph restored but Home was not recorded: {error}',
            )
            return
        client = getattr(self, '_home_services', {}).get('set_home')
        if client is None or not client.service_is_ready():
            self._finish_map_extend(
                pending,
                'pose graph restored but /robot/return_home/set_home is unavailable; '
                'set Home while stopped before Auto Mapping',
            )
            return
        self._map_extend_message = (
            f'Restoration verified for {pending["name"]}; recording Auto Mapping Home'
        )
        try:
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            self._finish_map_extend(
                pending, f'pose graph restored but Home could not be recorded: {exc}',
            )
            return
        pending['home_future'] = future
        future.add_done_callback(
            lambda response: self._on_map_extend_home_set(response, pending)
        )

    def _on_map_extend_home_set(
        self, future: Any, pending: dict[str, Any],
    ) -> None:
        if pending is not self._map_extend_pending:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._finish_map_extend(
                pending, f'pose graph restored but Home could not be recorded: {exc}',
            )
            return
        if not response.success:
            self._finish_map_extend(
                pending,
                'pose graph restored but Home was not recorded: '
                + (response.message or 'the robot has no fresh map pose'),
            )
            return
        self._exploration_home_pose = dict(pending['verified_pose'])
        self._home_requires_revalidation = False
        self._finish_map_extend(pending, None)

    def _finish_map_extend(
        self,
        pending: dict[str, Any],
        error: str | None,
        *,
        uncertain: bool = False,
    ) -> None:
        if pending is not self._map_extend_pending:
            return
        self._map_extend_pending = None
        self._map_extend_lockout = self._map_extend_lockout or uncertain
        self._map_extend_status = 'failed' if error else 'extended'
        self._map_extend_message = error or (
            f'Extended {pending["name"]}; SLAM accepted a fresh scan at the '
            'selected pose, restored graph node count, and fresh map/TF'
        )
        completion = pending['completion']
        if not completion.done():
            completion.set_result({'error': error} if error else {})

    def _supervise_map_extend(self, now: float) -> None:
        pending = self._map_extend_pending
        if pending is None or now - pending['started_at'] <= MAP_EXTEND_TIMEOUT_S:
            return
        future = pending['future']
        verified_service = pending['service_succeeded']
        self._finish_map_extend(
            pending,
            (
                'SLAM did not confirm the selected saved pose graph; '
                'keep the robot stopped and disarmed, then restart Mapping before retrying'
                if verified_service and not pending['graph_identity_verified'] else
                'SLAM did not confirm alignment from the first fresh scan; '
                'keep the robot stopped and disarmed, correct the starting pose, and retry'
                if verified_service else
                'map extension timed out before the service outcome was known; '
                'keep the robot stopped and disarmed, then restart Mapping'
            ),
            uncertain=(
                not verified_service or not pending['graph_identity_verified']
            ),
        )
        if future is not None and not future.done():
            try:
                future.cancel()
            except Exception:
                pass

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
                lambda response: self._on_map_serialized(
                    response, base_path, completion,
                )
            )
        except Exception as exc:
            completion.set_result({'error': f'map save service failed: {exc}'})

    def _on_map_serialized(
        self, future: Any, base_path: str, completion: Future[dict[str, Any]],
    ) -> None:
        try:
            result = future.result().result
        except Exception as exc:
            completion.set_result({'error': f'pose graph serialization failed: {exc}'})
            return
        if result == SerializePoseGraph.Response.RESULT_SUCCESS:
            with self._lock:
                graph_fresh = (
                    time.monotonic() - self._slam_graph_updated_at
                    <= SLAM_GRAPH_VISUALIZATION_MAX_AGE
                )
                graph_node_count = self._slam_graph_node_count if graph_fresh else None
                graph_node_anchors = self._metadata_graph_node_anchors(
                    graph_node_count, self._slam_graph_nodes,
                ) if graph_fresh else None
                graph_edge_anchors = self._metadata_graph_edge_anchors(
                    self._slam_graph_edges,
                ) if graph_fresh else None
            threading.Thread(
                target=self._write_saved_map_metadata,
                args=(
                    base_path, completion, graph_node_count, graph_node_anchors,
                    graph_edge_anchors,
                ),
                daemon=True,
            ).start()
        else:
            completion.set_result({'error': f'failed to write pose graph ({result})'})

    def _write_saved_map_metadata(
        self,
        base_path: str,
        completion: Future[dict[str, Any]],
        graph_node_count: int | None,
        graph_node_anchors: list[dict[str, int | float]] | None,
        graph_edge_anchors: list[dict[str, float]] | None,
    ) -> None:
        base = Path(base_path)
        try:
            create_saved_map_metadata(
                str(base.parent), f'{base.name}.yaml', graph_node_count,
                graph_node_anchors=graph_node_anchors,
                graph_edge_anchors=graph_edge_anchors,
            )
        except (OSError, RuntimeError, ValueError) as exc:
            completion.set_result({'error': f'failed to validate saved map bundle: {exc}'})
            return
        completion.set_result({})

    def _on_collision_monitor_state(self, message: CollisionMonitorState) -> None:
        now = time.monotonic()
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
            self._mission_safety_fault(
                'stale_sensors', 'Collision Monitor published an invalid state',
            )
            return
        self._collision_monitor_action_type = action
        self._collision_monitor_polygon_name = polygon
        self._collision_monitor_updated_at = now
        mission = getattr(self, '_mission', None)
        if mission is None:
            return
        if action == CollisionMonitorState.STOP and polygon == 'PolygonStop':
            if mission.obstacle_detected(now=now):
                self._mission_wait_started_at = now
                with self._lock:
                    self._mission_last_scan_receipt = self._scan_receipt
                self._request_mission_goal_cancel()
        elif action == CollisionMonitorState.STOP:
            cause = 'stale_sensors' if polygon == 'invalid source' else 'hardware_fault'
            self._mission_safety_fault(
                cause, f'Collision Monitor stopped on {polygon or "an unknown polygon"}',
            )

    def _mission_readiness_error(
        self,
        source: str,
        now: float,
    ) -> tuple[str, str] | None:
        if not self._operator_present(now):
            return 'session_loss', 'operator supervision is no longer present'
        if self.drive_mode != 'auto':
            return 'mode_change', 'mission is no longer in Auto mode'
        if getattr(self, '_runtime_mode_enabled', False) and (
            getattr(self, '_runtime_mode_status', 'fault') != 'ready'
        ):
            return 'mode_change', 'runtime topology is not ready'
        if self._stop_needed:
            return 'hardware_fault', 'navigation stop has not settled'
        if source == 'exploration':
            reason = self._exploration_readiness_error(now)
            if reason is not None:
                if 'localization' in reason.lower() or 'transform' in reason.lower():
                    cause = 'localization_loss'
                elif 'drive' in reason.lower() or 'controller' in reason.lower():
                    cause = 'hardware_fault'
                else:
                    cause = 'stale_sensors'
                return cause, reason

        with self._lock:
            freshness = dict(self._last_seen)
            map_snapshot = self._map
        if now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE:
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
        if getattr(self, '_nav2_lifecycle_clients', None) and (
            not self._nav2_lifecycle_ready(now)
        ):
            return 'mode_change', 'one or more Nav2 lifecycle servers are inactive'
        if not self._navigate.server_is_ready():
            return 'mode_change', 'Nav2 navigate_to_pose action is unavailable'
        return None

    def _invalidate_mission(self, cause: str, *, terminal_state: str) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None or mission.state not in {
            'planning', 'navigating', 'waiting_for_obstacle',
            'verifying_clearance', 'resuming', 'paused',
        }:
            return
        managed_return_home = mission.source == 'return_home'
        mission.invalidate(cause, terminal_state=terminal_state)
        if managed_return_home:
            self._cancel_managed_return_home()
            if getattr(self, '_exploration_return_home_status', None) == 'running':
                self._set_auto_return_home_status(
                    'skipped', mission.reason or 'Return Home mission was canceled',
                    self._exploration_return_home_session_id,
                )

    def _mission_safety_fault(self, cause: str, reason: str) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None or mission.state not in {
            'planning', 'navigating', 'waiting_for_obstacle',
            'verifying_clearance', 'resuming', 'paused',
        }:
            return
        self._invalidate_mission(cause, terminal_state='fault')
        if mission.source == 'exploration':
            self._invalidate_exploration(reason, terminal_state='blocked')
        else:
            if mission.source == 'return_home':
                self._set_auto_return_home_status(
                    'failed', reason, self._exploration_return_home_session_id,
                )
            self._request_mission_goal_cancel(force=True)

    def _request_mission_goal_cancel(self, *, force: bool = False) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None or (not force and not mission.needs_cancel):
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

    def _resume_held_mission_goal(self) -> dict[str, Any] | None:
        mission = self._mission
        if mission.goal is None or mission.mission_id is None:
            return {'error': 'held mission has no valid original goal'}
        source = mission.source
        exploration_session_id = (
            self._mission_exploration_session_id
            if source == 'exploration' else None
        )
        result = self._send_navigation_goal(
            {'type': 'navigate_goal', 'requestId': mission.mission_id, **mission.goal},
            Future(),
            behavior_tree=(
                self._explore_behavior_tree if source == 'exploration' else
                self._return_home_behavior_tree if source == 'return_home' else ''
            ),
            exploration_session_id=exploration_session_id,
            mission_source=source,
        )
        if result is not None:
            reason = result.get('error', 'Nav2 rejected the resumed goal')
            mission.goal_failed(str(reason))
            if source == 'exploration':
                self._exploration.resume_goal_rejected(mission.mission_id, str(reason))
            return result
        return None

    def _mission_tick(self) -> None:
        mission = getattr(self, '_mission', None)
        if mission is None:
            return
        if getattr(self, '_mission_cancel_pending', False):
            self._request_mission_goal_cancel(force=True)
            return
        if mission.state not in {
            'planning', 'navigating', 'waiting_for_obstacle',
            'verifying_clearance', 'resuming', 'paused',
        }:
            return
        now = time.monotonic()
        readiness = self._mission_readiness_error(mission.source or 'navigation', now)
        if readiness is not None:
            self._mission_safety_fault(*readiness)
            return
        if mission.needs_cancel:
            if (
                mission.source == 'exploration'
                and self._exploration.state == 'stopping'
            ):
                self._request_exploration_goal_cancel()
            else:
                self._request_mission_goal_cancel()
        if mission.state not in {'waiting_for_obstacle', 'paused'}:
            return
        if mission.state == 'paused' and not mission.pause_requires_clearance:
            return
        if mission.needs_cancel:
            return
        with self._lock:
            scan_receipt = self._scan_receipt
            scan_fresh = (
                now - self._last_seen.get('scan', -math.inf)
                <= EXPLORATION_SCAN_MAX_AGE
            )
        if scan_receipt <= self._mission_last_scan_receipt:
            return
        clear_state = (
            self._collision_monitor_action_type == CollisionMonitorState.DO_NOTHING
            and self._collision_monitor_polygon_name == ''
            and self._collision_monitor_updated_at > self._mission_wait_started_at
        )
        self._mission_last_scan_receipt = scan_receipt
        mission.observe_clearance(
            valid=scan_fresh,
            clear=clear_state,
            now=now,
            observation_id=scan_receipt,
        )
        if mission.state != 'verifying_clearance':
            return
        readiness = self._mission_readiness_error(mission.source or 'navigation', now)
        if readiness is not None:
            self._mission_safety_fault(*readiness)
            return
        if mission.begin_resume(readiness_ok=True):
            self._resume_held_mission_goal()

    def _send_navigation_goal(
        self,
        command: dict[str, Any],
        completion: Future[dict[str, Any]],
        *,
        behavior_tree: str = '',
        exploration_session_id: int | None = None,
        mission_source: str | None = None,
    ) -> dict[str, Any] | None:
        if not self._navigate.server_is_ready():
            return {'error': 'Nav2 navigate_to_pose action is unavailable'}
        mission = getattr(self, '_mission', None)
        resuming = mission is not None and mission.state == 'resuming'
        source = mission_source or (
            'exploration' if exploration_session_id is not None else 'navigation'
        )
        if mission is not None:
            readiness = self._mission_readiness_error(source, time.monotonic())
            if readiness is not None:
                return {'error': readiness[1]}
        requested_goal = {
            'x': command['x'], 'y': command['y'], 'yaw': command['yaw'],
        }
        if mission is not None:
            if resuming:
                if (
                    mission.mission_id != command['requestId']
                    or mission.goal != requested_goal
                ):
                    return {'error': 'mission resume must use its original goal'}
            elif not mission.start(
                command['requestId'], requested_goal, source=source,
            ):
                return {'error': 'another mission is active or the goal is invalid'}
            self._mission_exploration_session_id = exploration_session_id
        with self._lock:
            error = self._navigation.begin_goal(command['requestId'])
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
            return response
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
        mission = getattr(self, '_mission', None)
        resuming = mission is not None and mission.state == 'resuming'
        interrupted = mission is not None and mission.state in {
            'waiting_for_obstacle', 'paused',
        }
        mission_source = mission.source if mission is not None else None
        mission_was_invalidated = (
            mission is not None and mission.state in {'canceled', 'fault'}
        )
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
            if mission is not None:
                if resuming or interrupted:
                    mission.goal_failed(str(exc))
                else:
                    mission.goal_rejected(str(exc))
            if (
                exploration_owner is not None
                and self._exploration.session_id == exploration_owner[0]
            ):
                self._exploration.goal_response(
                    exploration_owner[1],
                    accepted=False,
                    now=time.monotonic(),
                    map_receipt=self._map_receipt,
                )
                if mission_source == 'exploration':
                    if resuming:
                        self._exploration.resume_goal_rejected(
                            exploration_owner[1], str(exc),
                        )
                    elif interrupted:
                        self._exploration.block(str(exc))
            if mission_source == 'return_home':
                self._cancel_managed_return_home()
                if not mission_was_invalidated:
                    self._set_auto_return_home_status(
                        'failed', f'Nav2 rejected the Home goal: {exc}',
                        self._exploration_return_home_session_id,
                    )
            if self._mission_cancel_pending:
                self._mission_cancel_pending = False
                self._mission_cancel_retry_at = -math.inf
            if not completion.done():
                completion.set_result(response)
            return
        if not handle.accepted:
            with self._lock:
                response = self._navigation.goal_response(False)
            rejection = 'Nav2 rejected the navigation goal'
            if mission is not None:
                if resuming or interrupted:
                    mission.goal_failed(rejection)
                else:
                    mission.goal_rejected(rejection)
            if (
                exploration_owner is not None
                and self._exploration.session_id == exploration_owner[0]
            ):
                self._exploration.goal_response(
                    exploration_owner[1],
                    accepted=False,
                    now=time.monotonic(),
                    map_receipt=self._map_receipt,
                )
                if mission_source == 'exploration':
                    if resuming:
                        self._exploration.resume_goal_rejected(
                            exploration_owner[1], rejection,
                        )
                    elif interrupted:
                        self._exploration.block(rejection)
            if mission_source == 'return_home':
                self._cancel_managed_return_home()
                if not mission_was_invalidated:
                    self._set_auto_return_home_status(
                        'failed', rejection, self._exploration_return_home_session_id,
                    )
            if self._mission_cancel_pending:
                self._mission_cancel_pending = False
                self._mission_cancel_retry_at = -math.inf
            if not completion.done():
                completion.set_result(response)
            return
        with self._lock:
            self._goal_handle = handle
            response = self._navigation.goal_response(True)
        if mission is not None and mission.state in {'planning', 'resuming'}:
            mission.goal_accepted()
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
            self._mission_cancel_pending = False
            self._request_exploration_goal_cancel()
        elif mission is not None and (mission.needs_cancel or self._mission_cancel_pending):
            self._request_mission_goal_cancel(force=self._mission_cancel_pending)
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
        self._mission_cancel_pending = False
        self._mission_cancel_retry_at = -math.inf
        self._mission_cancel_future = None
        mission = getattr(self, '_mission', None)
        held = (
            mission is not None
            and state == 'canceled'
            and mission.state in {'waiting_for_obstacle', 'paused'}
        )
        interrupted_failure = (
            mission is not None
            and state == 'failed'
            and mission.state in {'waiting_for_obstacle', 'paused'}
        )
        if held:
            mission.cancellation_settled()
            self._mission_cancel_future = None
            self._mission_cancel_retry_at = -math.inf
            if mission.state == 'paused' and mission.source == 'exploration':
                self._exploration.goal_paused(mission.mission_id)
        elif mission is not None and mission.state in {
            'navigating', 'waiting_for_obstacle', 'paused',
        }:
            if state == 'succeeded':
                mission.goal_reached()
            elif state == 'failed':
                mission.goal_failed('Nav2 aborted the active goal')
            else:
                mission.goal_failed('Nav2 canceled the active goal unexpectedly')
        if interrupted_failure and mission is not None:
            self._invalidate_exploration(
                'Nav2 failed while an obstacle wait or Pause was active',
                terminal_state='blocked',
            )
        if exploration_owner is not None and not held and not interrupted_failure:
            session_id, request_id = exploration_owner
            if self._exploration.session_id == session_id:
                managed = getattr(self, '_rviz_autonomy', None)
                if (state == 'succeeded' and self._exploration.current_goal_id == request_id
                        and managed is not None and managed['state'] == 'running'
                        and managed['kind'] == 'advance'):
                    self._rviz_bootstrapped = True
                self._exploration.goal_result(
                    request_id,
                    outcome=state,
                    now=time.monotonic(),
                    map_receipt=self._map_receipt,
                )
            self._exploration_cancel_future = None
            self._exploration_cancel_retry_at = -math.inf
        if (
            mission is not None and mission.source == 'return_home' and not held
            and self._exploration_return_home_status == 'running'
        ):
            if state == 'succeeded':
                self._set_auto_return_home_status(
                    'completed', 'Return Home mission completed',
                    self._exploration_return_home_session_id,
                )
            else:
                self._set_auto_return_home_status(
                    'failed', 'Return Home mission stopped before reaching Home',
                    self._exploration_return_home_session_id,
                )
                self._cancel_managed_return_home()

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
        if not self._explore_enabled and not self._runtime_mode_enabled:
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

    def _on_amcl_state(self, future: Any) -> None:
        try:
            active = future.result().current_state.id == 3
        except Exception:
            active = False
        with self._lock:
            self._localization_active = active
            self._localization_active_at = time.monotonic()

    def _map_mode_name(self) -> str:
        now = time.monotonic()
        with self._lock:
            amcl_active = (
                self._localization_active
                and now - self._localization_active_at <= 1.0
            )
        map_server_active = (
            self._map_load_client is not None
            and self._map_load_client.service_is_ready()
        )
        slam_active = self._save_map_client.service_is_ready()
        if amcl_active and map_server_active and not slam_active:
            return 'localization'
        if slam_active and not amcl_active and not map_server_active:
            return 'mapping'
        return 'unknown'

    def _map_operation_error(
        self,
        now: float,
        *,
        required_mode: str = 'localization',
        allow_extend_pending: dict[str, Any] | None = None,
        allow_preview_pending: dict[str, Any] | None = None,
    ) -> str | None:
        if self._mode not in {'robot', 'simulation'}:
            return 'Map operations are unavailable in this gateway mode'
        if self._map_mode_name() != required_mode:
            if required_mode == 'mapping':
                return 'Extend Existing is available only in Mapping mode'
            return 'Load a map and set its initial pose in Localization mode'
        if getattr(self, '_map_extend_lockout', False):
            return 'Map extension outcome is unknown; restart Mapping while stopped and disarmed'
        if self.drive_mode != 'manual':
            return 'Switch to Manual mode before changing map or initial pose'
        if self._stop_needed:
            return 'Waiting for the navigation stop to complete'
        if getattr(self, '_drive_control_pending', False):
            return 'Wait for the drive arm or disarm command to complete'
        operator_release = getattr(self, '_operator_release_completion', None)
        if operator_release is not None and not operator_release.done():
            return 'Wait for operator handoff to finish before changing the map'
        if self._map_load_pending is not None:
            return 'A map load is already in progress'
        if (
            getattr(self, '_map_preview_pending', None) is not None
            and self._map_preview_pending is not allow_preview_pending
        ):
            return 'A saved map preview is already in progress'
        if (
            getattr(self, '_map_extend_pending', None) is not None
            and self._map_extend_pending is not allow_extend_pending
        ):
            return 'A map extension is already in progress'
        map_save_pending = getattr(self, '_map_save_pending', None)
        if map_save_pending is not None and not map_save_pending[1].done():
            return 'A map save is already in progress'
        if (
            self._navigation.state in {'pending', 'active', 'canceling'}
            or self._goal_handle is not None
            or self._motion_pending
            or self._return_start is not None
        ):
            return 'Cancel and settle navigation or Return Home first'
        if self._exploration.state in {'running', 'stopping', 'paused'}:
            return 'Stop Auto Mapping before changing map or initial pose'
        if self._mode == 'robot':
            sample = self._drive_state.message(now)['payload']
            if sample is None or not sample['linked']:
                return 'A fresh robot drive link is required'
            if sample['armed']:
                return 'Disarm the robot before changing map or initial pose'
            if sample['returning_home']:
                return 'Wait for Return Home to finish before changing map or initial pose'
        elif self._teleop.watchdog.active:
            return 'Release Manual drive before changing the map'
        return None

    def _map_extend_error(
        self,
        now: float,
        *,
        pending: dict[str, Any] | None = None,
    ) -> str | None:
        error = self._map_operation_error(
            now, required_mode='mapping', allow_extend_pending=pending,
        )
        if error is not None:
            return error
        with self._lock:
            freshness = dict(self._last_seen)
        if not self._teleop.gate.is_fresh('odom', now, freshness):
            return 'Odometry is stale; wait for a fresh sample before extending the map'
        if now - freshness.get('scan', -math.inf) > EXPLORATION_SCAN_MAX_AGE:
            return 'LiDAR scan is stale; wait for a fresh sample before extending the map'
        client = self._deserialize_map_client
        if client is None or not client.service_is_ready():
            return '/slam_toolbox/deserialize_map is unavailable; start Mapping mode'
        return None

    def _map_preview_grid(self) -> GridSnapshot | None:
        preview = self._map_preview
        if not isinstance(preview, dict):
            return None
        try:
            origin = preview['origin']
            grid = GridSnapshot(
                width=preview['width'],
                height=preview['height'],
                resolution=preview['resolution'],
                origin_x=origin['x'],
                origin_y=origin['y'],
                origin_yaw=origin['yaw'],
                cells=tuple(preview['data']),
            )
        except (KeyError, TypeError, ValueError):
            return None
        return grid

    def _map_extend_pose_error(self, command: dict[str, Any]) -> str | None:
        if (
            command.get('name') != self._map_preview_loaded_name
            or command.get('map_id') != self._map_preview_map_id
            or self._map_preview_status != 'ready'
        ):
            return 'preview the selected map and keep its map identity selected before extending'
        values = (command.get('x'), command.get('y'), command.get('yaw'))
        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in values
        ):
            return 'starting pose position and yaw must be finite map-frame values'
        if not -math.pi <= command['yaw'] <= math.pi:
            return 'starting pose yaw must be within [-pi, pi]'
        grid = self._map_preview_grid()
        if grid is None or not is_valid_viewpoint(
            grid, (command['x'], command['y']), self._explore_clearance_m,
        ):
            return 'starting pose must lie in the selected map’s known free area with footprint clearance'
        return None

    def _map_manager_message(self) -> dict[str, Any]:
        now = time.monotonic()
        if now - self._map_catalog_cache_at >= 2.0:
            try:
                self._map_catalog_cache = list_saved_maps(self._maps_directory)
                self._map_catalog_error = None
            except (OSError, RuntimeError, ValueError) as exc:
                self._map_catalog_cache = []
                self._map_catalog_error = f'cannot list saved maps: {exc}'
            self._map_catalog_cache_at = now
        mode = self._map_mode_name()
        operation_error = self._map_operation_error(now)
        preview_error = self._map_preview_error(now)
        extend_error = self._map_extend_error(now)
        load_error = operation_error
        if load_error is None and not self._map_load_client.service_is_ready():
            load_error = 'map_server/load_map is unavailable; start Localization mode'
        if load_error is None and not self._map_catalog_cache:
            load_error = self._map_catalog_error or 'No saved maps are available'
        if preview_error is None and not self._map_catalog_cache:
            preview_error = self._map_catalog_error or 'No saved maps are available'
        preview_selected = (
            self._map_preview_status == 'ready'
            and self._map_preview_loaded_name is not None
            and self._map_preview_map_id is not None
        )
        graph_extension_compatible = (
            type(self._map_preview_graph_node_count) is int
            and self._map_preview_graph_node_count >= 2
            and isinstance(self._map_preview_graph_anchors, list)
            and len(self._map_preview_graph_anchors)
            == self._map_preview_graph_node_count
            and isinstance(self._map_preview_graph_edges, list)
            and bool(self._map_preview_graph_edges)
        )
        can_extend = (
            extend_error is None and preview_selected and graph_extension_compatible
        )
        initial_pose_error = operation_error
        if (
            initial_pose_error is None
            and self._home_requires_revalidation
            and self._loaded_map_name is None
        ):
            initial_pose_error = 'Confirm the loaded map update before setting the initial pose'
        if initial_pose_error is None:
            with self._lock:
                freshness = dict(self._last_seen)
                map_stamp_ns = self._map_ros_stamp_ns
            if now - freshness.get('map', -math.inf) >= EXPLORATION_MAP_MAX_AGE:
                initial_pose_error = 'Wait for a fresh map before setting the initial pose'
            elif map_stamp_ns is None:
                initial_pose_error = 'The current map has no valid timestamp'
        return {
            'version': 1,
            'type': 'map_manager',
            'payload': {
                'mode': mode,
                'runtimeMode': {
                    'enabled': getattr(self, '_runtime_mode_enabled', False),
                    'state': getattr(self, '_runtime_mode_status', 'unavailable'),
                    'mode': getattr(self, '_runtime_mode_current', None),
                    'reason': getattr(self, '_runtime_mode_reason', None),
                    'transitioning': getattr(self, '_runtime_mode_transition', None) is not None,
                    'requiresMappingRestart': getattr(self, '_map_extend_lockout', False),
                },
                'maps': list(self._map_catalog_cache),
                'catalogError': self._map_catalog_error,
                'canLoad': load_error is None,
                'loadReason': load_error,
                'canSetInitialPose': initial_pose_error is None,
                'initialPoseReason': initial_pose_error,
                'canPreview': preview_error is None,
                'previewReason': preview_error,
                'previewStatus': self._map_preview_status,
                'previewMessage': self._map_preview_message,
                'previewMap': self._map_preview_loaded_name,
                'previewMapId': self._map_preview_map_id,
                'canExtend': can_extend,
                'extendReason': (
                    extend_error
                    or (
                        'Preview a verified saved map before extending'
                        if not preview_selected else None
                    )
                    or (
                        'Re-save this map after SLAM has added at least two graph nodes'
                        if preview_selected and (
                            type(self._map_preview_graph_node_count) is not int
                            or self._map_preview_graph_node_count < 2
                        ) else None
                    )
                    or (
                        'Re-save this map with a complete pose graph identity before extending'
                        if preview_selected and not graph_extension_compatible else None
                    )
                    or (
                        self._map_catalog_error or 'No saved maps are available'
                        if not self._map_catalog_cache else None
                    )
                ),
                'extendStatus': self._map_extend_status,
                'extendMessage': self._map_extend_message,
                'loadStatus': self._map_load_status,
                'loadMessage': self._map_load_message,
                'loadedMap': self._loaded_map_name,
                'homeRequiresRevalidation': self._home_requires_revalidation,
                'initialPoseApplied': self._initial_pose_after_map_at is not None,
            },
        }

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
        if (
            getattr(self, '_map_load_client', None) is not None
            and (self._mode == 'robot' or getattr(self, '_runtime_mode_enabled', False))
        ):
            index = max(0, len(messages) - 1)
            messages.insert(index, self._map_manager_message())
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
                'readinessReason': ready_error,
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
        now = time.monotonic()
        if self._operator_present(now):
            return True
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
        supervisor = getattr(self, '_runtime_mode_supervisor', None)
        if supervisor is not None:
            try:
                supervisor.stop()
            except Exception as exc:
                self.get_logger().error(f'Could not stop runtime topology: {exc}')
        self._web.stop()
        self._navigate.destroy()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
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
