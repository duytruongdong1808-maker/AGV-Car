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

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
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
        self._lease_id = 'offline-preview-lease'
        self._owner = ''
        self._last_result = {'accepted': True, 'reason': 'Offline preview ready'}
        self._source = 'rviz'
        self._drive_mode = 'manual'
        self._armed = False
        self._lidar_status = 'unavailable'
        self._state_publisher = self.create_publisher(
            String, '/robot/operator/state', 1,
        )
        self.create_publisher(String, '/robot/operator/replies', 10)
        self.create_service(ClaimOperator, '/robot/operator/claim', self._claim)
        self.create_service(RenewOperator, '/robot/operator/renew', self._renew)
        self.create_service(ReleaseOperator, '/robot/operator/release', self._release)
        self.create_service(OperatorCommand, '/robot/operator/command', self._command)
        self.create_timer(0.5, self._publish_state)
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
        response.reason = 'Offline preview lease released' if response.accepted else 'Invalid preview lease'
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
        if kind == 'soft_stop':
            self._armed = False
        elif kind == 'drive_disarm':
            self._armed = False
        elif kind == 'drive_arm':
            self._armed = scenario != 'disconnected'
            if not self._armed:
                response.accepted = False
                response.reason = 'Mock robot is disconnected'
        elif kind == 'set_drive_mode':
            self._drive_mode = command.get('mode', 'manual')
        elif kind == 'lidar_motor':
            self._lidar_status = command.get('action', 'unavailable')
        elif kind == 'set_control_source':
            source = command.get('source')
            if source not in {'rviz', 'ps4'}:
                response.accepted = False
                response.reason = 'Control source must be rviz or ps4'
            else:
                self._armed = False
                self._source = source
        elif kind == 'navigate_goal':
            response.accepted = self.get_parameter('goal_result').value != 'rejected'
            response.reason = (
                'Simulated Nav Goal accepted' if response.accepted
                else 'Simulated Nav Goal rejected: preview rejection scenario'
            )
        elif kind in {'teleop_heartbeat', 'cancel_navigation', 'start_exploration',
                      'pause_exploration', 'resume_exploration', 'cancel_exploration',
                      'save_map', 'load_map', 'set_home', 'return_home',
                      'cancel_return_home', 'set_initial_pose', 'switch_map_mode'}:
            pass
        else:
            response.accepted = False
            response.reason = 'hardware commands are disabled in OFFLINE PREVIEW'

        self._last_result = {'accepted': response.accepted, 'reason': response.reason}
        self._publish_state()
        return response

    def _scenario_state(self):
        scenario = self.get_parameter('scenario').value
        linked = scenario != 'disconnected'
        source = 'ps4' if scenario in {'ps4_source', 'ps4_disconnected'} else self._source
        ps4_connected = scenario in {'ps4_source', 'rviz_source', 'ps4_disconnected'}
        ps4_active = scenario == 'ps4_source'
        lidar = {
            'lidar_running': 'running',
            'lidar_stopped': 'stopped',
            'lidar_fault': 'fault',
        }.get(scenario, self._lidar_status)
        self._lidar_status = lidar
        armed = self._armed
        drive_mode = 'auto' if scenario == 'auto' else self._drive_mode
        if scenario == 'disconnected':
            armed = False
        health = {
            'ros': True,
            'drive_link': linked,
            'lidar': lidar == 'running',
            'odometry': scenario != 'stale',
            'localization': scenario != 'stale',
        }
        return scenario, linked, source, ps4_connected, ps4_active, lidar, armed, drive_mode, health

    def _publish_state(self):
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
                'selected': source,
                'actual': source,
                'status': 'confirmed',
                'reason': '',
            },
            'ps4': {
                'receiver_available': scenario != 'ps4_disconnected',
                'connected': ps4_connected,
                'active': ps4_active,
            },
            'linked': linked,
            'armed': armed,
            'battery_v': None,
            'lidar': {'status': lidar, 'scan_hz': None},
            'drive_mode': drive_mode,
            'health': health,
            'navigation': {'state': mission_state, 'progress': 0, 'reason': ''},
            'mission': {'state': mission_state, 'source': 'navigation', 'reason': ''},
            'exploration': {'state': 'idle'},
            'latest_command': dict(self._last_result),
        }
        message = String()
        message.data = json.dumps({'type': 'operator_state', 'payload': payload})
        self._state_publisher.publish(message)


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
