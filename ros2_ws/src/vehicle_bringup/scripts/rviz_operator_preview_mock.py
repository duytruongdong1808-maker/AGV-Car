#!/usr/bin/env python3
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

"""Offline-only operator API and telemetry for the RViz owner preview."""

import json
import math
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from vehicle_operator_interfaces.srv import (
    ClaimOperator,
    OperatorCommand,
    ReleaseOperator,
    RenewOperator,
)


class RvizOperatorPreviewMock(Node):
    def __init__(self):
        super().__init__('rviz_operator_preview_mock')
        self.declare_parameter('scenario', 'connected_disarmed')
        self.declare_parameter('goal_result', 'accepted')
        scenario = self.get_parameter('scenario').value
        self._lease_id = 'offline-preview-lease'
        self._owner = ''
        self._last_result = {'accepted': True, 'reason': 'Offline preview ready'}
        self._source = 'ps4' if scenario in {'ps4_source', 'ps4_disconnected'} else 'rviz'
        self._source_switch_target = None
        self._source_switch_due = 0.0
        self._source_status = 'confirmed'
        self._source_reason = ''
        self._drive_mode = 'manual'
        self._armed = False
        self._motion_enabled = False
        self._map_mode = 'mapping'
        self._navigation_state = 'idle'
        self._mission_state = 'idle'
        self._mission_source = 'navigation'
        self._exploration_state = 'idle'
        self._lidar_status = {
            'lidar_running': 'running',
            'lidar_stopped': 'stopped',
            'lidar_fault': 'fault',
            'disconnected': 'unavailable',
        }.get(scenario, 'running')
        state_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._state_publisher = self.create_publisher(
            String, '/robot/operator/state', state_qos,
        )
        self._map_manager_publisher = self.create_publisher(
            String, '/robot/operator/map_manager', state_qos,
        )
        self._reply_publisher = self.create_publisher(String, '/robot/operator/replies', 10)
        self._map_publisher = self.create_publisher(OccupancyGrid, '/map', state_qos)
        self._global_costmap_publisher = self.create_publisher(
            OccupancyGrid, '/global_costmap/costmap', state_qos,
        )
        self._local_costmap_publisher = self.create_publisher(
            OccupancyGrid, '/local_costmap/costmap', state_qos,
        )
        self._scan_publisher = self.create_publisher(LaserScan, '/scan', 10)
        self._path_publisher = self.create_publisher(Path, '/plan', 10)
        self._local_path_publisher = self.create_publisher(Path, '/local_plan', 10)
        self._odom_publisher = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self._joint_state_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self._tf = TransformBroadcaster(self)
        self.create_service(ClaimOperator, '/robot/operator/claim', self._claim)
        self.create_service(RenewOperator, '/robot/operator/renew', self._renew)
        self.create_service(ReleaseOperator, '/robot/operator/release', self._release)
        self.create_service(OperatorCommand, '/robot/operator/command', self._command)
        self.create_timer(0.5, self._publish_state)
        self.create_timer(0.5, self._publish_scene)
        self._publish_state()

    def _claim(self, request, response):
        if self._owner and self._owner != request.client_id:
            response.granted = False
            response.lease_id = ''
            response.reason = 'Another preview client owns control'
            return response
        self._owner = request.client_id
        response.granted = True
        response.lease_id = self._lease_id
        response.reason = 'Offline preview lease granted'
        return response

    def _renew(self, request, response):
        response.renewed = request.client_id == self._owner and request.lease_id == self._lease_id
        response.reason = '' if response.renewed else 'Preview lease expired'
        return response

    def _release(self, request, response):
        response.accepted = request.client_id == self._owner and request.lease_id == self._lease_id
        response.reason = (
            'Offline preview lease released' if response.accepted else 'Invalid preview lease'
        )
        if response.accepted:
            self._armed = False
            self._owner = ''
        return response

    def _command(self, request, response):
        if request.client_id != self._owner or request.lease_id != self._lease_id:
            response.accepted = False
            response.reason = 'Claim the offline preview lease first'
            return response
        try:
            command = json.loads(request.command_json)
        except (TypeError, ValueError):
            response.accepted = False
            response.reason = 'Invalid preview command JSON'
            return response

        kind = command.get('type')
        scenario = self.get_parameter('scenario').value
        response.accepted = True
        response.reason = 'Simulated by OFFLINE PREVIEW'
        if kind in {'start_mapping', 'resume_mapping', 'operator_navigate_goal',
                    'operator_return_home'}:
            response.accepted = scenario not in {'disconnected', 'stale', 'ps4_source'}
            if response.accepted:
                self._mission_state = 'running'
                self._mission_source = kind
            else:
                response.reason = 'Simulated readiness or PS4 priority blocks mission'
        elif kind in {'stop_autonomy', 'remove_working_map'}:
            self._mission_state = 'idle'
            self._navigation_state = 'idle'
            self._exploration_state = 'idle'
        elif kind == 'soft_stop':
            self._armed = False
            self._motion_enabled = False
            self._drive_mode = 'manual'
            self._navigation_state = 'idle'
            self._mission_state = 'idle'
            self._exploration_state = 'idle'
        elif kind == 'drive_disarm':
            self._armed = False
            self._motion_enabled = False
            self._drive_mode = 'manual'
        elif kind == 'drive_arm':
            self._armed = scenario != 'disconnected'
            self._motion_enabled = False
            if not self._armed:
                response.accepted = False
                response.reason = 'Mock robot is disconnected'
        elif kind == 'set_drive_mode':
            self._drive_mode = command.get('mode', 'manual')
            if self._drive_mode == 'manual':
                self._navigation_state = 'idle'
                self._mission_state = 'idle'
        elif kind == 'lidar_motor':
            self._lidar_status = {
                'start': 'running', 'stop': 'stopped',
            }.get(command.get('action'), 'unavailable')
        elif kind == 'set_control_source':
            source = command.get('source')
            if source not in {'rviz', 'ps4'}:
                response.accepted = False
                response.reason = 'Control source must be rviz or ps4'
            elif source == self._source:
                self._source_status = 'confirmed'
                self._source_reason = ''
            else:
                self._armed = False
                self._motion_enabled = False
                self._drive_mode = 'manual'
                self._navigation_state = 'idle'
                self._mission_state = 'idle'
                self._exploration_state = 'idle'
                self._source_switch_target = source
                self._source_switch_due = time.monotonic() + 0.5
                self._source_status = 'pending'
                self._source_reason = 'Stopping mock motion and confirming source change'
        elif kind == 'navigate_goal':
            response.accepted = (
                self._source == 'rviz'
                and self.get_parameter('goal_result').value != 'rejected'
            )
            response.reason = (
                'Simulated Nav Goal accepted' if response.accepted else
                'RViz Nav Goal rejected: PS4 is the selected source'
                if self._source == 'ps4' else
                'Simulated Nav Goal rejected: preview rejection scenario'
            )
            if response.accepted:
                self._navigation_state = (
                    'waiting_for_obstacle' if scenario == 'obstacle_wait' else 'navigating'
                )
                self._mission_state = self._navigation_state
                self._mission_source = 'navigation'
        elif kind == 'cancel_navigation':
            self._navigation_state = 'idle'
            self._mission_state = 'idle'
        elif kind == 'teleop_heartbeat':
            response.accepted = self._source == 'rviz' and self._armed
            self._motion_enabled = (
                response.accepted and command.get('deadman') is True
                and any(command.get(key, 0.0) != 0.0 for key in ('vx', 'vy', 'wz'))
            )
            response.reason = (
                'Simulated Manual input accepted' if response.accepted else
                'RViz motion is blocked while PS4 is selected'
                if self._source == 'ps4' else 'Mock robot is disarmed'
            )
        elif kind in {'return_home', 'start_exploration', 'resume_exploration'}:
            response.accepted = self._source == 'rviz'
            if not response.accepted:
                response.reason = 'Autonomous motion is blocked while PS4 is selected'
            elif kind == 'start_exploration':
                self._exploration_state = 'running'
                self._mission_state = 'running'
                self._mission_source = 'exploration'
            elif kind == 'resume_exploration':
                self._exploration_state = 'running'
                self._mission_state = 'running'
            else:
                self._navigation_state = 'navigating'
                self._mission_state = 'navigating'
                self._mission_source = 'return_home'
        elif kind == 'pause_exploration':
            self._exploration_state = 'paused'
            self._mission_state = 'paused'
        elif kind in {'cancel_exploration', 'cancel_return_home'}:
            self._exploration_state = 'idle'
            self._navigation_state = 'idle'
            self._mission_state = 'idle'
        elif kind == 'switch_map_mode':
            self._map_mode = command.get('mode', self._map_mode)
        elif kind in {'save_map', 'load_map', 'preview_map', 'extend_map',
                      'set_home', 'set_initial_pose'}:
            pass
        else:
            response.accepted = False
            response.reason = 'hardware commands are disabled in OFFLINE PREVIEW'

        self._last_result = {'accepted': response.accepted, 'reason': response.reason}
        self._publish_state()
        reply = String()
        reply.data = json.dumps({
            'type': 'operator_reply',
            'payload': {
                'client_id': request.client_id,
                'requestId': command.get('requestId', ''),
                'ok': response.accepted,
                'result': {} if response.accepted else {'error': response.reason},
            },
        })
        self._reply_publisher.publish(reply)
        return response

    def _scenario_state(self):
        scenario = self.get_parameter('scenario').value
        linked = scenario != 'disconnected'
        source = self._source
        ps4_connected = scenario in {'ps4_source', 'rviz_source', 'ps4_disconnected'}
        ps4_active = scenario == 'ps4_source'
        lidar = self._lidar_status
        armed = self._armed
        drive_mode = 'auto' if scenario == 'auto' else self._drive_mode
        if scenario == 'disconnected':
            armed = False
        if scenario in {'disconnected', 'ps4_disconnected'}:
            self._motion_enabled = False
        health = {
            'ros': True,
            'drive_link': linked,
            'lidar': lidar == 'running',
            'odometry': scenario != 'stale',
            'localization': scenario != 'stale',
        }
        return (
            scenario, linked, source, ps4_connected, ps4_active, lidar, armed,
            drive_mode, health,
        )

    def _publish_scene(self):
        scenario = self.get_parameter('scenario').value
        lidar_status = self._scenario_state()[5]
        now = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.stamp = now
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.05
        grid.info.width = 60
        grid.info.height = 40
        grid.info.origin.position.x = -1.5
        grid.info.origin.position.y = -1.0
        grid.info.origin.orientation.w = 1.0
        cells = [0] * (grid.info.width * grid.info.height)
        for y in range(grid.info.height):
            for x in range(grid.info.width):
                if x in {0, grid.info.width - 1} or y in {0, grid.info.height - 1}:
                    cells[y * grid.info.width + x] = 100
        for x in range(20, 25):
            cells[22 * grid.info.width + x] = 100
        for y in range(10, 24):
            cells[y * grid.info.width + 38] = 100
        grid.data = cells
        self._map_publisher.publish(grid)
        self._global_costmap_publisher.publish(grid)
        self._local_costmap_publisher.publish(grid)

        if scenario != 'stale' and lidar_status == 'running':
            scan = LaserScan()
            scan.header.stamp = now
            scan.header.frame_id = 'lidar_link'
            scan.angle_min = -1.5
            scan.angle_max = 1.5
            scan.angle_increment = 0.05
            scan.range_min = 0.12
            scan.range_max = 8.0
            scan.scan_time = 0.1
            scan.ranges = [1.5 + 0.25 * math.sin(index * 0.2) for index in range(61)]
            self._scan_publisher.publish(scan)

        path = Path()
        path.header.stamp = now
        path.header.frame_id = 'map'
        for index in range(8):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = 0.05 * index
            pose.pose.position.y = 0.02 * index
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self._path_publisher.publish(path)
        self._local_path_publisher.publish(path)

        if scenario != 'stale':
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.orientation.w = 1.0
            self._odom_publisher.publish(odom)

            joint_state = JointState()
            joint_state.header.stamp = now
            joint_state.name = [
                'front_left_wheel_joint', 'front_right_wheel_joint',
                'rear_left_wheel_joint', 'rear_right_wheel_joint',
            ]
            joint_state.position = [0.0, 0.0, 0.0, 0.0]
            self._joint_state_publisher.publish(joint_state)

            map_to_odom = TransformStamped()
            map_to_odom.header.stamp = now
            map_to_odom.header.frame_id = 'map'
            map_to_odom.child_frame_id = 'odom'
            map_to_odom.transform.rotation.w = 1.0
            odom_to_base = TransformStamped()
            odom_to_base.header.stamp = now
            odom_to_base.header.frame_id = 'odom'
            odom_to_base.child_frame_id = 'base_footprint'
            odom_to_base.transform.rotation.w = 1.0
            self._tf.sendTransform([map_to_odom, odom_to_base])

    def _publish_state(self):
        if (
            self._source_switch_target is not None
            and time.monotonic() >= self._source_switch_due
        ):
            scenario = self.get_parameter('scenario').value
            if scenario == 'ps4_source' and self._source_switch_target == 'rviz':
                self._source_status = 'rejected'
                self._source_reason = 'PS4 input is active; release the controls and retry'
                self._last_result = {'accepted': False, 'reason': self._source_reason}
            else:
                self._source = self._source_switch_target
                self._source_status = 'confirmed'
                self._source_reason = ''
                self._last_result = {
                    'accepted': True, 'reason': 'Simulated source change confirmed',
                }
            self._source_switch_target = None
        (scenario, linked, source, ps4_connected, ps4_active, lidar, armed,
         drive_mode, health) = self._scenario_state()
        mission_state = 'waiting_for_obstacle' if scenario == 'obstacle_wait' else 'idle'
        payload = {
            'mode': 'offline_preview',
            'offline_preview': True,
            'preview_label': 'OFFLINE PREVIEW',
            'scenario': scenario,
            'operator': {
                'owner_client_id': self._owner,
                'owner_present': bool(self._owner),
                'handoff_pending': False,
            },
            'control_source': {
                'selected': self._source_switch_target or source,
                'actual': source,
                'status': self._source_status,
                'reason': self._source_reason,
                'ps4_receiver_available': scenario != 'ps4_disconnected',
                'ps4_connected': ps4_connected,
                'ps4_active': ps4_active,
            },
            'ps4': {
                'receiver_available': scenario != 'ps4_disconnected',
                'connected': ps4_connected,
                'active': ps4_active,
            },
            'linked': linked,
            'drive_status': {
                'version': 3,
                'linked': linked,
                'armed': armed,
                'motion_enabled': self._motion_enabled,
                'auto_locked': False,
                'lease_age_ms': 0 if linked else None,
                'stop_reason': 'none' if linked else 'unlinked',
                'rtt_ms_p95': None,
                'loss': 0.0,
                'state_age_s': 0.0 if linked else None,
                'boot_id': 1 if linked else None,
                'control_source': source,
                'ps4_receiver_ready': scenario != 'ps4_disconnected',
                'ps4_connected': ps4_connected,
                'ps4_active': ps4_active,
            },
            'hardware_status': (
                {'status': {'battery_v': 12.4}} if linked else None
            ),
            'lidar_status': {
                'available': lidar != 'unavailable',
                'motor': {
                    'running': 'RUN', 'stopped': 'STOP', 'fault': 'FAULT',
                }.get(lidar, 'UNAVAILABLE'),
                'status': lidar,
                'error': 'Simulated LiDAR fault' if lidar == 'fault' else '',
            },
            'armed': armed,
            'battery_v': None,
            'lidar': {'status': lidar, 'scan_hz': None},
            'drive_mode': drive_mode,
            'health': health,
            'navigation': {'state': mission_state, 'progress': 0, 'reason': ''},
            'mission': {'state': mission_state, 'source': 'navigation', 'reason': ''},
            'exploration': {'state': 'idle'},
            'autonomy': {
                'state': self._mission_state,
                'kind': self._mission_source,
                'reason': self._last_result.get('reason', ''),
            },
            'latest_command': dict(self._last_result),
        }
        message = String()
        message.data = json.dumps({'type': 'operator_state', 'payload': payload})
        self._state_publisher.publish(message)
        map_manager = String()
        map_manager.data = json.dumps({
            'type': 'map_manager',
            'payload': {
                'mode': self._map_mode,
                'runtimeMode': {
                    'enabled': True, 'state': 'ready', 'mode': self._map_mode,
                    'reason': '', 'transitioning': False,
                    'requiresMappingRestart': False,
                },
                'maps': [],
                'catalogError': 'Offline preview has no saved map catalog',
                'canLoad': False,
                'loadReason': 'Unavailable in the offline preview',
                'canSetInitialPose': False,
                'initialPoseReason': 'Unavailable in the offline preview',
                'canPreview': False,
                'previewReason': 'Unavailable in the offline preview',
                'previewStatus': 'unavailable',
                'previewMessage': 'Offline preview uses a fixed map fixture',
                'previewMap': None,
                'previewMapId': None,
                'canExtend': False,
                'extendReason': 'Unavailable in the offline preview',
                'extendStatus': 'unavailable',
                'extendMessage': None,
                'loadStatus': 'unavailable',
                'loadMessage': None,
                'loadedMap': None,
                'homeRequiresRevalidation': False,
                'initialPoseApplied': False,
            },
        })
        self._map_manager_publisher.publish(map_manager)


def main(args=None):
    rclpy.init(args=args)
    node = RvizOperatorPreviewMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
