#!/usr/bin/env python3
"""Prove guarded smoother replacement and fresh start on isolated Gazebo graphs."""

import json
import os
from pathlib import Path
import signal
import sys
import time

from std_msgs.msg import Bool, String
from vehicle_operator_interfaces.msg import CollisionSample, GuardedVelocity
from vehicle_robot_link.velocity_source_reader import VelocitySourceReader

from validate_minimal_nav import Acceptance, CLIENT, ClaimOperator, TERMINAL, Twist, rclpy, speed


class SmootherRestart(Acceptance):
    def __init__(self, log, launch_pid):
        super().__init__(log)
        self.launch_pid = launch_pid
        self.armed = False
        self.collision = None
        self.last_smoother_motion = None
        self.last_smoother_zero = None
        self.check_zero = False
        self.motion_lanes = set()
        self.drive = self.create_publisher(String, '/robot/drive_state', 1)
        self.hardware = self.create_publisher(String, '/robot/hardware_status', 1)
        self.present = self.create_publisher(Bool, '/robot/operator_present', 1)
        self.create_subscription(CollisionSample, '/robot/navigation/collision_sample',
                                 self.on_collision, 1)
        self.create_subscription(GuardedVelocity, '/robot/nav2/cmd_vel_limited',
                                 self.on_guarded_velocity, 10)
        self.create_subscription(Twist, '/robot/nav2/controller_verified',
                                 self.on_verified_velocity, 10)
        self.create_subscription(Twist, '/cmd_vel_navigation', self.on_navigation_velocity, 10)
        self.reader = VelocitySourceReader(self.context.get_domain_id())
        self.create_timer(0.05, self.publish_fixture_state)

    def publish_fixture_state(self):
        self.drive.publish(String(data=json.dumps({
            'version': 3, 'linked': True, 'armed': self.armed, 'motion_enabled': self.armed,
            'auto_locked': self.armed, 'lease_age_ms': 10,
            'stop_reason': 'none' if self.armed else 'operator_stop', 'rtt_ms_p95': 20.0,
            'loss': 0.0, 'state_age_s': 0.0, 'boot_id': 4, 'control_source': 'rviz',
            'ps4_receiver_ready': True, 'ps4_connected': False, 'ps4_active': False,
        })))
        self.hardware.publish(String(data=json.dumps({
            'version': 1, 'age_s': 0.0,
            'status': {
                'state': 'ready', 'fault': 'none', 'stop_reason': 'none', 'battery_v': 7.8,
                'control': {'snapshot_stale': False},
                'calibration': {'drive_ready': True, 'odometry_ready': True},
                'hardware': {name: True for name in
                             ('motor_driver', 'motor_driver_io_ok', 'imu',
                              'heartbeat', 'loop_task_watchdog')},
            },
        })))
        self.present.publish(Bool(data=bool(self.lease and self.armed)))

    def on_collision(self, message):
        self.collision = message

    def on_guarded_velocity(self, message):
        self.record_motion('guarded', message.velocity, proof_clear=message.sample.clear,
                           proof_age_s=(time.monotonic_ns() - message.sample.steady_ns) / 1e9,
                           proof_epoch=message.sample.stop_epoch,
                           observed_epoch=self.collision.stop_epoch if self.collision else None)
        if self.check_zero and speed(message.velocity) > 1e-5:
            raise RuntimeError('guarded command became nonzero after standstill')

    def on_verified_velocity(self, message):
        self.record_motion('verified', message)

    def on_navigation_velocity(self, message):
        self.record_motion('collision_monitor', message)

    def record_motion(self, lane, message, **info):
        if lane not in self.motion_lanes and speed(message) > 0.05:
            self.motion_lanes.add(lane)
            self.record('first_motion_command', lane=lane, speed=speed(message), **info)

    def on_cmd(self, message):
        super().on_cmd(message)
        if self.check_zero and self.cmd > 1e-5:
            raise RuntimeError('drivetrain command became nonzero after standstill')

    def tick(self):
        super().tick()
        controller = self.reader.take(0)
        if controller is not None:
            velocity, info = controller
            self.record_motion('controller', velocity, gid=info['publisher_gid'].hex(),
                               source_age_s=(time.time_ns() - info['source_timestamp']) / 1e9)
        sample = self.reader.take(1)
        if sample is not None:
            velocity, info = sample
            self.record_motion('smoother', velocity, gid=info['publisher_gid'].hex())
            if speed(velocity) > 1e-5:
                self.last_smoother_motion = sample
            elif speed(velocity) <= 1e-9:
                self.last_smoother_zero = info

    def smoother_gid(self):
        publishers = self.get_publishers_info_by_topic('/cmd_vel_smoothed')
        if len(publishers) == 1 and publishers[0].node_name == 'velocity_smoother':
            return bytes(publishers[0].endpoint_gid)
        return None

    def smoother_pid(self):
        children = Path(f'/proc/{self.launch_pid}/task/{self.launch_pid}/children')
        for value in children.read_text().split():
            pid = int(value)
            try:
                exe = Path(os.readlink(f'/proc/{pid}/exe')).name
                if exe == 'guarded_velocity_smoother' and os.getpgid(pid) == self.launch_pid:
                    return pid
            except (FileNotFoundError, ProcessLookupError):
                continue
        return None

    def ready(self):
        return (self.state.get('mode') == 'simulation' and self.state.get('valid')
                and self.state.get('pose') and self.truth
                and self.state['health'].get('controller')
                and self.state['health'].get('nav2_unready') == []
                and self.collision is not None and self.collision.clear
                and self.smoother_gid() is not None)

    def claim_and_arm(self):
        self.until(lambda: self.ready() and self.claim.service_is_ready()
                   and self.renew.service_is_ready() and self.command.service_is_ready(),
                   185, 'Gazebo, operator, and guarded navigation ready')
        claim = self.claim.call_async(ClaimOperator.Request(client_id=CLIENT))
        self.until(claim.done, 5, 'new operator lease')
        result = claim.result()
        if not result.granted or not result.lease_id:
            raise RuntimeError(f'operator lease rejected: {result.reason}')
        self.lease, self.renew_at = result.lease_id, time.monotonic()
        self.armed = True
        self.record('simulated_arm', lease_acquired=True)
        end = time.monotonic() + 1.0
        self.until(lambda: time.monotonic() >= end, 2, 'fresh simulated drive telemetry')

    def replace(self):
        self.start_goal('before-restart', 1.65)
        self.until(lambda: self.last_smoother_motion is not None and self.cmd > 0.05
                   and self.truth[3] > 0.05, 5, 'old goal driving from real smoother')
        old_gid = self.smoother_gid()
        velocity, info = self.last_smoother_motion
        old_pid = self.smoother_pid()
        if not old_pid or not old_gid or info['publisher_gid'] != old_gid:
            raise RuntimeError('cannot identify the active isolated smoother writer and process')
        self.record('smoother_killed', pid=old_pid, gid=old_gid.hex(),
                    last_velocity_x=velocity.linear.x)
        os.kill(old_pid, signal.SIGKILL)
        terminal = self.until(lambda: self.mission_state('before-restart', TERMINAL),
                              10, 'old mission terminal')
        self.record('old_goal_terminal', mission=terminal)
        if terminal['state'] not in {'fault', 'blocked', 'canceled'} or terminal['resumeAllowed']:
            raise RuntimeError(f'old goal was not safely terminated: {terminal}')
        self.stopped('before replacement smoother activation', dwell=0.5)
        self.check_zero = True
        new_pid = self.until(lambda: (pid if (pid := self.smoother_pid()) != old_pid else None),
                             8, 'replacement smoother process')
        after_ns = time.time_ns()
        # The ordinary Nav2 lifecycle manager detects the lost bond and brings
        # the respawned smoother back through its regular configure/activate path.
        new_gid = self.until(lambda: (gid if (gid := self.smoother_gid()) != old_gid else None),
                             25, 'changed smoother DDS writer')
        self.record('smoother_replaced', old_gid=old_gid.hex(), new_gid=new_gid.hex(), pid=new_pid)
        fresh_zero = self.until(
            lambda: self.last_smoother_zero if self.last_smoother_zero
            and self.last_smoother_zero['publisher_gid'] == new_gid
            and self.last_smoother_zero['source_timestamp'] > after_ns else None,
            15, 'fresh zero from the replacement smoother',
        )
        self.record('replacement_zero', gid=new_gid.hex(), source_ns=fresh_zero['source_timestamp'])
        self.stopped('after smoother replacement and before a new Start', dwell=3.0)
        result = self.mission_state('before-restart', TERMINAL)
        if not result or result['state'] != terminal['state'] or result['resumeAllowed']:
            raise RuntimeError(f'old mission became resumable: {result}')
        replay = self.create_publisher(Twist, '/robot/nav2/controller_verified', 1)
        self.until(lambda: replay.get_subscription_count() > 0, 4, 'replay connected to smoother')
        before_replay = self.last_smoother_motion
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            replay.publish(velocity)
            self.tick()
            if self.last_smoother_motion is not before_replay:
                raise RuntimeError('replacement smoother emitted motion during old command replay')
        self.destroy_publisher(replay)
        self.record('old_command_replay_rejected', x=velocity.linear.x,
                    original_gid=old_gid.hex(), replay_writer=self.get_name())
        fence = Path(os.environ['ROS_HOME']) / 'nav_supervisor-188.unresolved'
        self.until(lambda: not fence.exists(), 8, 'terminal handoff accepted from new writer')
        self.record('replacement_handoff_resolved', gid=new_gid.hex())
        self.until(self.ready, 15, 'navigation graph ready before an explicit new Start')
        self.stopped('same stack after handoff and before new Start', dwell=1.0)
        self.check_zero = False
        self.start_goal('after-smoother-restart', 0.85)
        self.until(lambda: self.cmd > 0.05 and self.truth[3] > 0.05, 5, 'new goal driving')
        result = self.until(lambda: self.mission_state('after-smoother-restart', TERMINAL),
                            20, 'new mission terminal in the same stack')
        self.record('replacement_fresh_goal_terminal', mission=result)
        if result['state'] != 'goal_reached':
            raise RuntimeError(f'new goal did not reach its target: {result}')
        self.stopped('after the new goal', dwell=2.0)
        print('[PASS] replacement GID observed, no replay or auto-resume, new Start reached goal')

    def recover(self):
        self.stopped('clean isolated stack before a fresh Start', dwell=2.0)
        self.start_goal('after-safe-recovery', 0.85)
        self.until(lambda: self.cmd > 0.05 and self.truth[3] > 0.05, 5, 'fresh goal driving')
        result = self.until(lambda: self.mission_state('after-safe-recovery', TERMINAL),
                            20, 'new mission terminal')
        self.record('fresh_goal_terminal', mission=result)
        if result['state'] != 'goal_reached':
            raise RuntimeError(f'fresh goal did not reach its target: {result}')
        self.stopped('after the fresh goal', dwell=2.0)
        print('[PASS] fresh Start reached its goal after full isolated stack recovery')


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '188'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.environ.get('GZ_PARTITION', '').startswith('agv_smoother_restart_')):
        raise SystemExit('refusing to run outside isolated Gazebo acceptance')
    phase, path, launch_pid = sys.argv[1:]
    rclpy.init(args=[])
    with Path(path).open('w', encoding='utf-8') as log:
        node = SmootherRestart(log, int(launch_pid))
        try:
            node.claim_and_arm()
            if phase == 'replacement':
                node.replace()
            elif phase == 'recovery':
                node.recover()
            else:
                raise RuntimeError(f'unknown phase: {phase}')
        finally:
            node.armed = False
            node.publish_fixture_state()
            node.reader.close()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
