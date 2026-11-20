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
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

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


class ReturnHomeNode(Node):
    """Allow at most one authorized goal on the real robot's Nav2 lane."""

    def __init__(self) -> None:
        """Set up return policy, velocity gate, and optional Nav2 action proxy."""
        super().__init__('return_home')
        nav2 = self.declare_parameter('nav2', False).value
        self._policy = ReturnHomePolicy()
        self._drive: dict = {}
        self._drive_at = -math.inf
        self._present_until = -math.inf
        self._goal: _Goal | None = None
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
        self.create_subscription(String, '/robot/drive_state', self._on_drive, 1)
        self.create_subscription(Bool, '/robot/operator_present', self._on_operator, 1)
        self.create_service(Trigger, '/robot/return_home/start', self._start)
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
        if self.get_clock().now().nanoseconds - stamp.nanoseconds > 1_000_000_000:
            return None
        p, q = sample.transform.translation, sample.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return {'x': p.x, 'y': p.y, 'yaw': yaw}

    def _on_drive(self, message: String) -> None:
        try:
            sample = json.loads(message.data)
            loss, rtt = sample['loss'], sample['rtt_ms_p95']
            if (type(sample['version']) is not int or sample['version'] != 2
                    or type(sample['armed']) is not bool
                    or not isinstance(sample['stop_reason'], str)
                    or type(loss) not in (int, float) or not 0 <= loss <= 1
                    or (rtt is not None and (type(rtt) not in (int, float)
                                             or not math.isfinite(rtt) or rtt < 0))):
                return
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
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
            if was_returning:
                self._publish()
        if reason is not None:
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

    def _begin_return(self, reason: str) -> str | None:
        if self._downstream is None or not self._downstream.server_is_ready():
            return 'Nav2 navigate_to_pose action is unavailable'
        error = self._policy.start(reason)
        if error is None:
            self._publish()
            self._stop_goal()
            self._send_home_if_idle()
        return error

    def _start(self, _, response):
        error = self._begin_return('manual')
        response.success = error is None
        response.message = error or 'Return home requested'
        return response

    def _cancel(self, request, response):
        if self._policy.returning:
            return self._stop(request, response)
        response.success = True
        response.message = 'No return in progress'
        return response

    def _stop(self, _, response):
        self._policy.finish('cancel')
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

    def _admit_goal(self, _) -> GoalResponse:
        if (self._policy.armed and not self._policy.returning and self._goal is None
                and self._downstream.server_is_ready()):
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def _accept_goal(self, handle) -> None:
        goal = _Goal(dashboard=handle, result=Future())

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
        if self._goal is not None:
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
        elif self._policy.returning:
            reason = 'succeeded' if status == GoalStatus.STATUS_SUCCEEDED else 'failed'
            self._policy.finish(reason)
            self._publish()
        self._send_home_if_idle()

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
        if not self._policy.armed or goal is None or goal.cancel or goal.handle is None:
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
