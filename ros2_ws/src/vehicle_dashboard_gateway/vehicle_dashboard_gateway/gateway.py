"""ROS 2 node backing the local mecanum robot dashboard."""

from __future__ import annotations

from collections import deque
from concurrent.futures import Future
import copy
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
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_msgs.msg import TFMessage

from .safety import TeleopWatchdog
from .transforms import laser_scan_to_points, quaternion_to_yaw
from .web_server import DashboardWebServer


class DashboardGateway(Node):
    def __init__(self) -> None:
        super().__init__('vehicle_dashboard_gateway')
        self.declare_parameter('static_directory', '')
        self.declare_parameter('robot_mode', 'simulation')
        self.declare_parameter('max_lidar_points', 360)

        mode = str(self.get_parameter('robot_mode').value)
        if mode not in {'simulation', 'robot'}:
            raise ValueError("robot_mode must be 'simulation' or 'robot'")
        self._mode = mode
        self._max_lidar_points = int(self.get_parameter('max_lidar_points').value)
        if self._max_lidar_points <= 0 or self._max_lidar_points > 2000:
            raise ValueError('max_lidar_points must be in [1, 2000]')

        self._lock = threading.Lock()
        self._commands: deque[tuple[dict[str, Any], Future[dict[str, Any]]]] = deque()
        # With a 20 Hz timer, a 0.45 s watchdog guarantees the final zero is
        # published no later than 0.5 s after the last browser heartbeat.
        self._watchdog = TeleopWatchdog(timeout=0.45)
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
        self._lidar: list[dict[str, float]] = []
        self._controller_active = False
        self._localization_active = False
        self._navigation: dict[str, Any] = {
            'state': 'idle',
            'progress': 0,
            'distanceRemaining': None,
        }
        self._initial_nav_distance: float | None = None
        self._goal_handle: Any = None

        self._velocity_publisher = self.create_publisher(Twist, '/cmd_vel_dashboard', 10)
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        tf_static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(
            JointState,
            '/joint_states',
            lambda _: self._seen('joint_states'),
            qos_profile_sensor_data,
        )
        self.create_subscription(TFMessage, '/tf', lambda _: self._seen('tf'), reliable_qos)
        self.create_subscription(
            TFMessage,
            '/tf_static',
            lambda _: self._seen('tf_static'),
            tf_static_qos,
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
        self._navigate = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.create_timer(0.05, self._control_tick)
        self.create_timer(2.0, self._health_tick)

        token = secrets.token_urlsafe(32)
        static_directory = str(self.get_parameter('static_directory').value)
        self._web = DashboardWebServer(
            token=token,
            static_directory=static_directory,
            dispatch=self.dispatch,
            snapshot=self.snapshot,
        )
        self._web.start()
        self.get_logger().info('Dashboard gateway is listening on loopback only.')
        self.get_logger().info(f'Open this private session URL: {self._web.launch_url}')

    def _seen(self, source: str) -> None:
        with self._lock:
            self._last_seen[source] = time.monotonic()

    def _on_map(self, message: OccupancyGrid) -> None:
        origin = message.info.origin
        try:
            yaw = quaternion_to_yaw(
                origin.orientation.x,
                origin.orientation.y,
                origin.orientation.z,
                origin.orientation.w,
            )
        except (TypeError, ValueError):
            yaw = 0.0
        payload = {
            'width': int(message.info.width),
            'height': int(message.info.height),
            'resolution': float(message.info.resolution),
            'origin': {
                'x': float(origin.position.x),
                'y': float(origin.position.y),
                'yaw': yaw,
            },
            'data': list(message.data),
        }
        with self._lock:
            self._map = payload
            self._last_seen['map'] = time.monotonic()

    def _on_scan(self, message: LaserScan) -> None:
        points = laser_scan_to_points(
            message.ranges,
            message.angle_min,
            message.angle_increment,
            message.range_min,
            message.range_max,
            max_points=self._max_lidar_points,
        )
        with self._lock:
            self._lidar = [{'x': x, 'y': y} for x, y in points]
            self._last_seen['scan'] = time.monotonic()

    def _on_odom(self, message: Odometry) -> None:
        pose = message.pose.pose
        twist = message.twist.twist
        try:
            yaw = quaternion_to_yaw(
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            )
        except (TypeError, ValueError):
            yaw = 0.0
        with self._lock:
            self._pose = {'x': float(pose.position.x), 'y': float(pose.position.y), 'yaw': yaw}
            self._velocity = {
                'vx': float(twist.linear.x),
                'vy': float(twist.linear.y),
                'wz': float(twist.angular.z),
            }
            self._last_seen['odom'] = time.monotonic()

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            freshness = dict(self._last_seen)
            valid = (
                now - freshness.get('odom', -math.inf) <= 1.5
                and (
                    now - freshness.get('map', -math.inf) <= 10.0
                    or now - freshness.get('scan', -math.inf) <= 1.5
                )
            )
            payload = {
                'mode': self._mode,
                'valid': valid,
                'stamp': int(time.time() * 1000),
                'pose': dict(self._pose),
                'velocity': dict(self._velocity),
                'map': copy.deepcopy(self._map),
                'lidar': copy.deepcopy(self._lidar),
                'health': {
                    'ros': any(now - value <= 2.0 for value in freshness.values()),
                    'controller': self._controller_active,
                    'lidar': now - freshness.get('scan', -math.inf) <= 1.5,
                    'localization': self._localization_active and (
                        now - freshness.get('odom', -math.inf) <= 1.5
                    ),
                },
                'navigation': dict(self._navigation),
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
        queued: list[tuple[dict[str, Any], Future[dict[str, Any]]]] = []
        with self._lock:
            while self._commands:
                queued.append(self._commands.popleft())
        for command, future in queued:
            try:
                response = self._handle_command(command)
            except Exception as exc:  # keep malformed/runtime failures off web loop
                self.get_logger().error(f'Dashboard command failed: {exc}')
                response = {'error': str(exc)}
            if not future.done():
                future.set_result(response)

        next_command = self._watchdog.poll(time.monotonic())
        if next_command is not None:
            self._velocity_publisher.publish(self._twist(next_command))

    def _handle_command(self, command: dict[str, Any]) -> dict[str, Any]:
        kind = command['type']
        if kind == 'teleop_heartbeat':
            self._watchdog.heartbeat(
                time.monotonic(),
                (command['vx'], command['vy'], command['wz']),
                command['deadman'],
            )
            return {}
        if kind in {'soft_stop', '_disconnect_stop'}:
            self._watchdog.stop()
            return {}
        if kind == 'navigate_goal':
            return self._send_navigation_goal(command)
        if kind == 'cancel_navigation':
            if self._goal_handle is None:
                return {'error': 'no active navigation goal'}
            self._goal_handle.cancel_goal_async()
            with self._lock:
                self._navigation = {
                    'state': 'canceled',
                    'progress': self._navigation['progress'],
                    'distanceRemaining': self._navigation['distanceRemaining'],
                }
            return {}
        return {'error': 'unsupported command'}

    def _send_navigation_goal(self, command: dict[str, Any]) -> dict[str, Any]:
        if not self._navigate.server_is_ready():
            return {'error': 'Nav2 navigate_to_pose action is unavailable'}
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = command['x']
        goal.pose.pose.position.y = command['y']
        half_yaw = command['yaw'] * 0.5
        goal.pose.pose.orientation.z = math.sin(half_yaw)
        goal.pose.pose.orientation.w = math.cos(half_yaw)
        self._initial_nav_distance = None
        with self._lock:
            self._navigation = {'state': 'active', 'progress': 0, 'distanceRemaining': None}
        future = self._navigate.send_goal_async(goal, feedback_callback=self._on_nav_feedback)
        future.add_done_callback(self._on_goal_response)
        return {}

    def _on_goal_response(self, future: Any) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Nav2 rejected dashboard goal: {exc}')
            with self._lock:
                self._navigation = {'state': 'idle', 'progress': 0, 'distanceRemaining': None}
            return
        if not handle.accepted:
            with self._lock:
                self._navigation = {'state': 'idle', 'progress': 0, 'distanceRemaining': None}
            return
        self._goal_handle = handle
        result = handle.get_result_async()
        result.add_done_callback(self._on_nav_result)

    def _on_nav_feedback(self, feedback_message: Any) -> None:
        remaining = max(0.0, float(feedback_message.feedback.distance_remaining))
        if self._initial_nav_distance is None:
            self._initial_nav_distance = max(remaining, 0.001)
        ratio = 1.0 - remaining / self._initial_nav_distance
        progress = int(max(0.0, min(100.0, 100.0 * ratio)))
        with self._lock:
            self._navigation = {
                'state': 'active',
                'progress': progress,
                'distanceRemaining': round(remaining, 3),
            }

    def _on_nav_result(self, future: Any) -> None:
        try:
            status = future.result().status
        except Exception:
            status = GoalStatus.STATUS_ABORTED
        state = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(status, 'idle')
        with self._lock:
            self._navigation = {
                'state': state,
                'progress': 100 if state == 'succeeded' else self._navigation['progress'],
                'distanceRemaining': (
                    0.0
                    if state == 'succeeded'
                    else self._navigation['distanceRemaining']
                ),
            }
        self._goal_handle = None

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

    def _on_amcl_state(self, future: Any) -> None:
        try:
            active = future.result().current_state.id == 3
        except Exception:
            active = False
        with self._lock:
            self._localization_active = active

    def destroy_node(self) -> bool:
        self._watchdog.stop()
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
