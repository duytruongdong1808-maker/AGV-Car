#!/usr/bin/env python3
"""Drive the warehouse mission and independently score the Gazebo trajectory."""

import argparse
import csv
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from validate_nav_goal import NavigationAcceptance, _load_world_geometry, quaternion_yaw
from warehouse_yield import CartReleaseGate, cart_gate_returns


CART_TOPIC = '/warehouse_cart/odom'
STAGING_GOAL = (2.90, -0.80)
# Keep the rectangular footprint south of the rack until its east end clears.
AISLE_EXIT_GOAL = (3.94, -0.68)
DELIVERY_GOAL = (4.60, 0.65)


def stamp(message):
    return Time.from_msg(message.header.stamp).nanoseconds / 1e9


def yaw(orientation):
    return quaternion_yaw(orientation.x, orientation.y, orientation.z, orientation.w)


class WarehouseAcceptance(NavigationAcceptance):
    def __init__(self, geometry, trace):
        super().__init__(*STAGING_GOAL, 180.0, 0.35, geometry, CART_TOPIC, (0.48, 0.48))
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.trace = trace
        self.phase = 'staging'
        self.cart_stamp = None
        self.truth_pose = None
        self.last_pair_time = None
        self.longest_pair_gap = 0.0
        self.pairs = 0
        self.scan = None
        self.odom = None
        self.create_subscription(LaserScan, '/scan', self._scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_callback, qos_profile_sensor_data)

    def _scan_callback(self, message):
        self.scan = message

    def _odom_callback(self, message):
        self.odom = message

    def _dynamic_callback(self, message):
        self.cart_stamp = stamp(message)
        super()._dynamic_callback(message)

    def _truth_callback(self, message):
        robot_stamp = stamp(message)
        cart_xy = self.dynamic_obstacle_xy
        pose = message.pose.pose
        self.truth_pose = (pose.position.x, pose.position.y)
        if self.cart_stamp is not None and abs(robot_stamp - self.cart_stamp) <= 0.15:
            self.pairs += 1
            if self.last_pair_time is not None:
                self.longest_pair_gap = max(self.longest_pair_gap, robot_stamp - self.last_pair_time)
            self.last_pair_time = robot_stamp
        else:
            self.dynamic_obstacle_xy = None
        super()._truth_callback(message)
        self.trace.writerow((
            self.phase, robot_stamp, *self.truth_pose, yaw(pose.orientation),
            self.cart_stamp, *(cart_xy or ('', '')),
        ))
        self.dynamic_obstacle_xy = cart_xy

    def _navigate(self, goal, deadline):
        self.goal_x, self.goal_y = goal
        handle = self._wait_for_future(
            self.action_client.send_goal_async(self._goal_message()), deadline,
        )
        if handle is None or not handle.accepted:
            raise RuntimeError(f'Nav2 rejected the {self.phase} goal {goal}')
        result = self._wait_for_future(handle.get_result_async(), deadline)
        if result is None:
            self._wait_for_future(handle.cancel_goal_async(), time.monotonic() + 2.0)
            raise RuntimeError(f'{self.phase} goal {goal} timed out')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{self.phase} goal {goal} returned action status {result.status}')

    def _wait_for_crossing(self):
        gate = CartReleaseGate()
        started = self.get_clock().now().nanoseconds / 1e9
        last_scan = started
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.scan is None or self.odom is None:
                continue
            scanned_at = stamp(self.scan)
            if scanned_at <= last_scan or abs(stamp(self.odom) - scanned_at) > 0.25:
                continue
            try:
                transform = self.tf_buffer.lookup_transform(
                    'odom', self.scan.header.frame_id, Time.from_msg(self.scan.header.stamp),
                ).transform
            except TransformException:
                continue
            last_scan = scanned_at
            twist = self.odom.twist.twist
            if math.hypot(twist.linear.x, twist.linear.y) > 0.025 or abs(twist.angular.z) > 0.08:
                gate.observe(scanned_at, None)
                continue
            returns = cart_gate_returns(
                self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                self.scan.range_min, self.scan.range_max,
                (transform.translation.x, transform.translation.y, yaw(transform.rotation)),
            )
            if gate.observe(scanned_at, returns):
                print(f'[INFO] yielded for {scanned_at - started:.2f} sim s at staging. '
                      f'Outbound cart detected at t={scanned_at:.2f} with {returns} LiDAR returns.')
                return
        raise RuntimeError('no fresh outbound cart passage detected while stationary at staging')

    def run(self):
        if not self.action_client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('/navigate_to_pose action server unavailable')
        deadline = time.monotonic() + self.timeout
        # Start the evaluator before motion so the staging approach is scored too.
        warmup_deadline = time.monotonic() + 5.0
        while self.pairs < 5 and time.monotonic() < warmup_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.pairs < 5:
            raise RuntimeError('ground-truth evaluator could not pair robot and cart odometry')
        self._navigate(STAGING_GOAL, min(deadline, time.monotonic() + 65.0))
        self.phase = 'waiting'
        self._wait_for_crossing()
        self.phase = 'crossing'
        self._navigate(AISLE_EXIT_GOAL, deadline)
        self.phase = 'delivering'
        self._navigate(DELIVERY_GOAL, deadline)

        if self.collision:
            x, y = self.collision_pose
            raise RuntimeError(f'collision envelope entered at world ({x:.3f}, {y:.3f})')
        now = self.get_clock().now().nanoseconds / 1e9
        if (self.pairs < 30 or self.longest_pair_gap > 0.25
                or now - self.last_pair_time > 0.25):
            raise RuntimeError(f'incomplete ground-truth trajectory, {self.pairs} pairs, '
                               f'longest gap {self.longest_pair_gap:.2f} sim s')
        if self.min_dynamic_clearance <= 0.0:
            raise RuntimeError(f'cart clearance {self.min_dynamic_clearance:.3f} m must be positive')
        world_error = math.dist(self.truth_pose, DELIVERY_GOAL)
        if world_error > self.max_error:
            raise RuntimeError(f'world delivery error {world_error:.3f} m exceeds {self.max_error:.3f} m')
        print(f'[PASS] Nav2 delivery succeeded with {world_error:.3f} m world error, '
              f'{self.min_dynamic_clearance:.3f} m minimum cart clearance and {self.pairs} paired samples.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path)
    parser.add_argument('output', type=Path)
    options = parser.parse_args()
    bridge = Path(get_package_prefix('ros_gz_bridge')) / 'lib' / 'ros_gz_bridge' / 'parameter_bridge'
    with (options.output / 'bridge.log').open('w') as bridge_log, \
            (options.output / 'trajectory.csv').open('w', newline='') as trace_file:
        trace = csv.writer(trace_file)
        trace.writerow(('phase', 'sim_time_s', 'robot_x_m', 'robot_y_m', 'robot_yaw_rad',
                        'cart_time_s', 'cart_x_m', 'cart_y_m'))
        with subprocess.Popen(
            [bridge, f'{CART_TOPIC}@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
            stdout=bridge_log, stderr=subprocess.STDOUT,
        ) as process:
            try:
                rclpy.init()
                node = WarehouseAcceptance(_load_world_geometry(options.world), trace)
                try:
                    node.run()
                    return 0
                finally:
                    node.destroy_node()
            except (RuntimeError, OSError, ValueError) as error:
                print(f'[FAIL] {error}', file=sys.stderr)
                return 1
            finally:
                if rclpy.ok():
                    rclpy.shutdown()
                process.terminate()
                try:
                    process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    process.kill()


if __name__ == '__main__':
    sys.exit(main())
