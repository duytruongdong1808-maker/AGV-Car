#!/usr/bin/env python3
"""Exercise the RViz operator service on an isolated Gazebo-only ROS graph."""

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from vehicle_operator_interfaces.srv import ClaimOperator, OperatorCommand, RenewOperator


TERMINAL = {'goal_reached', 'fault', 'blocked', 'canceled'}
CLIENT = 'gazebo-minimal-nav-acceptance'


def speed(twist):
    return max(math.hypot(twist.linear.x, twist.linear.y), abs(twist.angular.z))


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ahead(x, y, yaw, metres):
    return x + math.cos(yaw) * metres, y + math.sin(yaw) * metres


class Acceptance(Node):
    def __init__(self, log):
        super().__init__('minimal_nav_acceptance')
        self.log = log
        self.state = {}
        self.truth = None
        self.truth_count = 0
        self.cmd = None
        self.blockage_start = None
        self.blockage_travel = 0.0
        self.replies = {}
        self.lease = ''
        self.renew_at = math.inf
        self.renew_future = None
        self.claim = self.create_client(ClaimOperator, '/robot/operator/claim')
        self.renew = self.create_client(RenewOperator, '/robot/operator/renew')
        self.command = self.create_client(OperatorCommand, '/robot/operator/command')
        self.create_subscription(String, '/robot/operator/state', self.on_state, 10)
        self.create_subscription(String, '/robot/operator/replies', self.on_reply, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)

    def record(self, event, **fields):
        self.log.write(json.dumps({'t': time.monotonic(), 'event': event, **fields}) + '\n')
        self.log.flush()

    def on_state(self, msg):
        self.state = json.loads(msg.data)['payload']

    def on_reply(self, msg):
        reply = json.loads(msg.data)['payload']
        if 'requestId' in reply:
            self.replies[reply['requestId']] = reply
        self.record('operator_reply', reply=reply)

    def on_truth(self, msg):
        p = msg.pose.pose.position
        sample = (p.x, p.y, heading(msg.pose.pose.orientation), speed(msg.twist.twist))
        self.truth = sample
        self.truth_count += 1
        if self.blockage_start is not None:
            x, y, yaw = self.blockage_start
            along = (sample[0] - x) * math.cos(yaw) + (sample[1] - y) * math.sin(yaw)
            self.blockage_travel = max(self.blockage_travel, along)
        self.record('odometry', x=sample[0], y=sample[1], yaw=sample[2], speed=sample[3])

    def on_cmd(self, msg):
        self.cmd = speed(msg)
        self.record('cmd_vel', speed=self.cmd)

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.025)
        if self.renew_future is not None and self.renew_future.done():
            response = self.renew_future.result()
            self.renew_future = None
            if self.renew_at != math.inf and not response.renewed:
                raise RuntimeError(f'operator lease unexpectedly lost: {response.reason}')
        if self.renew_future is None and time.monotonic() >= self.renew_at:
            self.renew_future = self.renew.call_async(
                RenewOperator.Request(client_id=CLIENT, lease_id=self.lease),
            )
            self.renew_at = time.monotonic() + 0.2

    def until(self, predicate, seconds, label, *, request_id=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.tick()
            value = predicate()
            if request_id is not None:
                reply = self.replies.get(request_id, {})
                if reply and not reply['ok']:
                    raise RuntimeError(f'{label}: {reply["result"]}')
            if value:
                return value
        raise RuntimeError(f'{label} timed out; mission={self.state.get("mission")}, '
                           f'nav={self.state.get("navigation")}, truth={self.truth}, '
                           f'cmd={self.cmd}, health={self.state.get("health")}')

    def submit(self, kind, request_id, **fields):
        job = self.command.call_async(OperatorCommand.Request(
            client_id=CLIENT,
            lease_id=self.lease,
            command_json=json.dumps({'type': kind, 'requestId': request_id, **fields}),
        ))
        self.until(job.done, 5, f'{request_id} service')
        response = job.result()
        if not response.accepted:
            raise RuntimeError(f'{request_id} rejected by service: {response.reason}')

    def mission_state(self, request_id, states):
        mission = self.state.get('mission', {})
        if mission.get('missionId') == request_id and mission.get('state') in states:
            return mission
        return None

    def start_goal(self, name, metres):
        self.submit('set_drive_mode', f'auto-{name}', mode='auto')
        self.until(lambda: self.state.get('drive_mode') == 'auto', 5, 'Auto mode')
        pose = self.state['pose']
        start = self.truth
        x, y = ahead(pose['x'], pose['y'], pose['yaw'], metres)
        self.submit('navigate_goal', name, x=x, y=y, yaw=pose['yaw'])
        self.record('goal', name=name, x=x, y=y, yaw=pose['yaw'], metres=metres)
        self.until(
            lambda: (math.dist(self.truth[:2], start[:2]) >= 0.18
                     and self.mission_state(name, {'navigating'})),
            28, f'{name} actual progress', request_id=name,
        )
        return start, x, y

    def stopped(self, name, dwell=3.0):
        # Require fresh odometry throughout the dwell and a command observed as
        # zero, not merely the absence of messages.
        self.until(lambda: self.truth[3] < 0.035 and self.cmd is not None
                   and self.cmd <= 1e-5, 12, f'{name} zero command and actual standstill')
        start, old_count, deadline = self.truth, self.truth_count, time.monotonic() + dwell
        while time.monotonic() < deadline:
            self.tick()
            if (self.truth[3] >= 0.035 or self.cmd > 1e-5
                    or math.dist(self.truth[:2], start[:2]) > 0.04):
                raise RuntimeError(f'{name} moved after terminal state')
        if self.truth_count - old_count < 6:
            raise RuntimeError(f'{name} lacks fresh ground-truth samples while stopped')
        self.record('stopped', name=name, x=start[0], y=start[1], dwell_s=dwell)

    def gazebo(self, verb, msg_type, request):
        args = ['gz', 'service', '-s', f'/world/mecanum_test/{verb}', '--reqtype',
                msg_type, '--reptype', 'gz.msgs.Boolean', '--timeout', '4000',
                '--req', request]
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True) as proc:
            try:
                self.until(lambda: proc.poll() is not None, 6, f'Gazebo {verb}')
                output, _ = proc.communicate()
            except BaseException:
                proc.kill()
                raise
        self.record('gazebo', verb=verb, reply=output)
        if proc.returncode != 0 or 'data: true' not in output:
            raise RuntimeError(f'Gazebo {verb} did not confirm success: {output}')

    def run(self):
        self.until(lambda: self.state.get('mode') == 'simulation'
                   and self.state.get('valid') and self.state.get('pose')
                   and self.state['health'].get('controller') and self.truth
                   and self.state['health'].get('nav2_unready') == []
                   and self.claim.service_is_ready() and self.renew.service_is_ready()
                   and self.command.service_is_ready(), 35, 'Gazebo live SLAM and operator ready')
        job = self.claim.call_async(ClaimOperator.Request(client_id=CLIENT))
        self.until(job.done, 5, 'claim')
        answer = job.result()
        if not answer.granted or not answer.lease_id:
            raise RuntimeError(f'simulation operator claim failed: {answer.reason}')
        self.lease = answer.lease_id
        self.renew_at = time.monotonic()

        start, x, y = self.start_goal('clear', 0.9)
        result = self.until(lambda: self.mission_state('clear', TERMINAL), 35, 'clear goal result')
        self.record('terminal', name='clear', mission=result)
        pose = self.state.get('pose')
        if (result['state'] != 'goal_reached' or not pose
                or math.hypot(pose['x'] - x, pose['y'] - y) > 0.23
                or math.dist(self.truth[:2], start[:2]) < 0.65):
            raise RuntimeError(f'clear goal did not physically reach the target: {result}')
        self.stopped('clear')

        self.start_goal('blocked', 1.6)
        start = self.truth
        self.blockage_start = start[:3]
        x, y = ahead(*start[:3], 0.65)
        box = '<box><size>0.30 0.70 0.50</size></box>'
        sdf = (
            '<sdf version="1.9"><model name="minimal_nav_blocker"><static>true</static>'
            f'<pose>{x} {y} 0.25 0 0 {start[2]}</pose><link name="body">'
            f'<collision name="physical"><geometry>{box}</geometry></collision>'
            f'<visual name="lidar_target"><geometry>{box}</geometry></visual>'
            '</link></model></sdf>'
        )
        self.gazebo('create', 'gz.msgs.EntityFactory', f'sdf: {json.dumps(sdf)}')
        self.record('blocker_inserted', x=x, y=y)
        result = self.until(
            lambda: self.mission_state('blocked', TERMINAL), 16, 'blocked goal result',
        )
        self.record('terminal', name='blocked', mission=result)
        if result['state'] not in {'blocked', 'fault'} or result['resumeAllowed']:
            raise RuntimeError(f'blocked goal did not terminate: {result}')
        self.stopped('blocked')
        if self.blockage_travel > 0.31:
            raise RuntimeError(f'vehicle crossed the stop boundary: {self.blockage_travel:.3f} m')
        self.record('blocked_travel', metres=self.blockage_travel)
        self.blockage_start = None
        self.gazebo('remove', 'gz.msgs.Entity', 'name: "minimal_nav_blocker" type: MODEL')
        self.stopped('obstacle removed', dwell=4.0)
        if not self.mission_state('blocked', {'blocked', 'fault'}):
            raise RuntimeError('blocked goal was not terminal after obstruction was removed')

        self.start_goal('lease-expired', 1.1)
        self.renew_at = math.inf
        result = self.until(
            lambda: self.mission_state('lease-expired', TERMINAL), 8, 'expired lease result',
        )
        self.record('terminal', name='lease-expired', mission=result)
        if (result['state'] not in {'fault', 'canceled'}
                or result['resumeAllowed'] or self.state['operator']['owner_present']
                or 'session' not in (result['reason'] or '')):
            raise RuntimeError(f'lease expiration did not terminate the active goal: {result}')
        self.stopped('lease-expired', dwell=4.0)
        print('[PASS] live SLAM goal reached, blockage terminal, and lost lease stopped motion')


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '187'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.environ.get('GZ_PARTITION', '').startswith('agv_minimal_nav_')):
        raise SystemExit('refusing to run outside the isolated Gazebo acceptance environment')
    path = Path(sys.argv[1])
    rclpy.init(args=[])
    with path.open('w', encoding='utf-8') as log:
        node = Acceptance(log)
        try:
            node.run()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
