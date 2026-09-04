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

"""Exercise teleop priority and timeout handoff on the live twist mux."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class MuxAcceptance(Node):
    def __init__(self) -> None:
        super().__init__('twist_mux_acceptance')
        self.navigation_publisher = self.create_publisher(
            Twist, '/cmd_vel_navigation', 10
        )
        self.teleop_publisher = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.last_output: Twist | None = None
        self.create_subscription(Twist, '/cmd_vel', self._output_callback, 10)

    def _output_callback(self, message: Twist) -> None:
        self.last_output = message

    @staticmethod
    def _command(x: float) -> Twist:
        message = Twist()
        message.linear.x = x
        return message

    def phase(
        self,
        duration: float,
        navigation_x: float,
        teleop_x: float | None,
        expected_x: float,
        label: str,
    ) -> None:
        self.last_output = None
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.navigation_publisher.publish(self._command(navigation_x))
            if teleop_x is not None:
                self.teleop_publisher.publish(self._command(teleop_x))
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.last_output is None:
            raise RuntimeError(f'{label}: mux did not publish /cmd_vel')
        if abs(self.last_output.linear.x - expected_x) > 0.08:
            raise RuntimeError(
                f'{label}: expected linear.x={expected_x:.2f}, '
                f'got {self.last_output.linear.x:.2f}'
            )
        self.get_logger().info(
            f'[PASS] {label}: /cmd_vel linear.x={self.last_output.linear.x:.2f}'
        )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=0.5)
    args = parser.parse_args()
    rclpy.init()
    node = MuxAcceptance()
    try:
        # A second publisher would bypass arbitration and make the safety
        # contract unverifiable. Wait for the expected endpoint instead of
        # using a fixed discovery sleep, since WSL2 startup latency varies.
        discovery_deadline = time.monotonic() + 10.0
        publisher_names: list[str] = []
        while time.monotonic() < discovery_deadline:
            publishers = node.get_publishers_info_by_topic('/cmd_vel')
            publisher_names = sorted(
                f'{info.node_namespace.rstrip("/")}/{info.node_name}'
                for info in publishers
            )
            # Fast DDS can expose an endpoint before its node metadata and
            # report the two _NODE_*_UNKNOWN_ placeholders briefly. Do not
            # mistake that discovery window for a bypass publisher.
            unexpected = [
                name
                for name in publisher_names
                if name != '/twist_mux' and '_NODE_' not in name
            ]
            if unexpected:
                raise RuntimeError(
                    'unexpected /cmd_vel publisher(s): '
                    + ', '.join(unexpected)
                )
            if '/twist_mux' in publisher_names:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
        if publisher_names != ['/twist_mux']:
            raise RuntimeError(
                'expected /twist_mux to be the only /cmd_vel publisher; '
                f'found {publisher_names or "none"}'
            )
        node.get_logger().info('[PASS] /cmd_vel has exactly one publisher: /twist_mux')
        # Warm up DDS discovery and prove the lower-priority navigation source.
        node.phase(1.2, 0.12, None, 0.12, 'navigation source')
        # Teleop is higher priority and must immediately displace navigation.
        node.phase(1.2, 0.12, 0.80, 0.80, 'teleop override')
        # Stop teleop. The mux must fall back after its configured timeout.
        node.phase(
            max(1.2, args.timeout + 0.5),
            0.12,
            None,
            0.12,
            'teleop timeout handoff',
        )
        print('ALL MUX CASES PASS')
        return 0
    except RuntimeError as exc:
        print(f'[FAIL] {exc}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
