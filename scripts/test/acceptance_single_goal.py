#!/usr/bin/env python3
"""Offline real-profile smoke test. Run from a sourced Jazzy workspace."""
import json
import math
import os
from pathlib import Path
import secrets
import signal
import socket
import subprocess
import tempfile
import threading
from time import monotonic as clock, sleep

import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vehicle_lidar.protocol import estimate_acquisition_stamp
from vehicle_operator_interfaces.srv import (
    ClaimOperator, OperatorCommand, ReleaseOperator, RenewOperator,
)
from vehicle_robot_link.drive_link import (
    COMMAND, PORT, STATE, WELCOME, Kind, decode, encode,
)


class Hub:
    def __init__(self, key):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', PORT))
        self.sock.settimeout(.005)
        self.key = key
        self.session = self.ack = self.reason = 0
        self.ps4 = True
        self.ps4_active = False
        self.auto = self.armed = False
        self.online = self.odom = self.scan = True
        self.motion = []
        self.stops = []
        self.x = self.v = 0.
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def receive(self, data, addr):
        p = decode(self.key, data)
        if p.kind == Kind.HELLO:
            self.challenge = p.payload + secrets.token_bytes(16)
            self.sock.sendto(encode(self.key, Kind.CHALLENGE, 0, 1, self.challenge), addr)
        elif p.kind == Kind.JOIN and p.payload == self.challenge:
            self.session += 1
            self.peer = addr
            self.seq = 1
            self.last = self.ack = 0
            self.armed = self.auto = False
            self.v = 0.
            welcome = WELCOME.pack(p.payload[:16], 42, .3, 1., 250, 1000)
            self.sock.sendto(encode(self.key, Kind.WELCOME, self.session, 1, welcome), addr)
            print('JOIN', self.session)
        elif self.session and p.session_id == self.session and p.seq > self.last:
            self.last = p.seq
            if p.kind == Kind.SET_SOURCE and not self.armed:
                self.ps4 = bool(p.payload[0])
                self.reason = 0
                print('SOURCE', 'ps4' if self.ps4 else 'rviz')
            elif p.kind == Kind.ARM and not self.ps4:
                self.armed = True
                self.reason = 0
            elif p.kind == Kind.STOP:
                self.stops.append(clock())
                self.armed = self.auto = False
                self.v = 0.
                self.reason = 6
            elif p.kind == Kind.CMD:
                self.ack = p.seq
                x, y, w, flags = COMMAND.unpack(p.payload)
                self.auto = self.armed and bool(flags & 1)
                if any((x, y, w)):
                    self.motion.append((clock(), x, y, w, self.auto, self.ps4))
                self.v = x if self.auto else 0.
                self.cmd_at = clock()

    def run(self):
        prev = clock()
        while not self.done.is_set():
            try:
                data, addr = self.sock.recvfrom(512)
                if self.online:
                    self.receive(data, addr)
            except socket.timeout:
                pass
            now = clock()
            if now - prev < .045:
                continue
            if now - getattr(self, 'cmd_at', 0) > .25:
                self.v = 0.
            self.x += self.v * (now - prev)
            prev = now
            if self.online and self.session:
                flags = (192 | self.ps4 * 32 | self.armed * 9 |
                         self.auto * 16 | self.ps4_active * 4 | self.odom * 2)
                state = STATE.pack(42, int(now * 1e6) & 0xffffffff, self.ack, flags,
                                   self.reason, 0, self.x, 0., 0., self.v, 0., 0., 0, 0)
                self.seq += 1
                self.sock.sendto(encode(self.key, Kind.STATE, self.session, self.seq, state),
                                 self.peer)


def exercise(node, hub, launch):
    status = dict(state='ready', fault='none', stop_reason='none', battery_v=8.1,
                  control=dict(snapshot_stale=False),
                  calibration=dict(drive_ready=True, odometry_ready=True),
                  hardware=dict(motor_driver=True, motor_driver_io_ok=True, imu=True,
                                heartbeat=True, loop_task_watchdog=True))
    hw = node.create_publisher(String, '/robot/hardware_status', 1)
    scan = node.create_publisher(LaserScan, '/scan_raw', 1)
    goal = node.create_publisher(PoseStamped, '/operator/rviz_goal_candidate', 1)
    replies, drive, gateway = {}, {}, {}
    clients = {name: node.create_client(t, '/robot/operator/' + name) for name, t in (
        ('claim', ClaimOperator), ('command', OperatorCommand),
        ('renew', RenewOperator), ('release', ReleaseOperator))}

    def reply(msg):
        p = json.loads(msg.data)['payload']
        replies[p['requestId']] = p

    node.create_subscription(String, '/robot/operator/replies', reply, 10)
    node.create_subscription(String, '/robot/operator/state',
                             lambda msg: gateway.update(json.loads(msg.data)['payload']), 1)
    node.create_subscription(String, '/robot/drive_state',
                             lambda msg: drive.update(json.loads(msg.data)), 1)
    rays = [i * math.pi / 360 - math.pi for i in range(720)]

    hardware_age = 0.

    def sensors():
        status['stop_reason'] = 'none/driving' if hub.armed else 'command-source-disconnected'
        hw.publish(String(data=json.dumps(dict(version=1, age_s=hardware_age, status=status))))
        if hub.scan:
            msg = LaserScan()
            msg.header.frame_id = 'lidar_link'
            # Like scan_node, stamp the first ray, not the receipt of the full sweep.
            receive_time = node.get_clock().now().to_msg()
            msg.header.stamp.sec, msg.header.stamp.nanosec = estimate_acquisition_stamp(
                receive_time.sec, receive_time.nanosec, 100_000,
            )
            msg.angle_min, msg.angle_max = rays[0], rays[-1]
            msg.angle_increment = math.pi / 360
            msg.range_min, msg.range_max, msg.scan_time = .08, 10., .1
            msg.ranges = [min((3 - math.copysign(hub.x, math.cos(a))) /
                              max(1e-6, abs(math.cos(a))), 2 / max(1e-6, abs(math.sin(a))))
                          for a in rays]
            scan.publish(msg)

    node.create_timer(.1, sensors)
    lease = dict(client_id='offline-rviz')

    def wait(test, label, seconds=12):
        until = clock() + seconds
        while not test():
            if launch.poll() is not None or not hub.thread.is_alive() or clock() > until:
                raise RuntimeError((label, drive, gateway.get('health'), hub.motion[-2:]))
            rclpy.spin_once(node, timeout_sec=.02)

    def delay(t):
        end = clock() + t
        wait(lambda: clock() >= end, 'delay', t + 2)

    def call(name, req):
        future = clients[name].call_async(req)
        wait(future.done, name)
        return future.result()

    def submit(kind, **kw):
        token = secrets.token_hex(8)
        print('REQUEST', kind, kw)
        data = json.dumps(dict(type=kind, requestId=token, **kw))
        response = call('command', OperatorCommand.Request(**lease, command_json=data))
        assert response.accepted, response.reason
        return token

    def command(kind, **kw):
        token = submit(kind, **kw)
        wait(lambda: token in replies, kind)
        assert replies[token]['ok'], replies[token]

    wait(lambda: drive.get('control_source') == 'ps4' and
         all(c.service_is_ready() for c in clients.values()), 'PS4', 60)
    wait(lambda: 'bt_navigator' in node.get_node_names(), 'Nav2', 75)
    delay(9)
    # Wait for a fresh authenticated snapshot to propagate to Gateway.
    gateway.clear()
    wait(lambda: drive.get('linked') and drive.get('ps4_connected')
         and drive.get('state_age_s', math.inf) < .5
         and (gateway.get('drive_status') or {}).get('linked')
         and gateway['drive_status'].get('ps4_active') is False, 'fresh PS4 state', 15)
    result = call('claim', ClaimOperator.Request(**lease))
    assert result.granted, result.reason
    lease['lease_id'] = result.lease_id
    renew = node.create_timer(.3, lambda: clients['renew'].call_async(RenewOperator.Request(**lease)))
    command('set_control_source', source='rviz')
    wait(lambda: drive.get('control_source') == 'rviz', 'take control')
    assert node.count_publishers('/map') > 0, 'live SLAM map is missing'
    assert node.count_publishers('/robot/operator/state') > 0, 'operator state is missing'
    assert node.count_publishers('/robot/operator/map_manager') == 0, (
        'saved Map Manager must not publish in single-goal robot profile')

    def confirm_owner(case, *, expect_expired=False):
        # Only a new scenario may take authority again. Never retry an Arm or goal.
        before = len(hub.motion)
        current = call('renew', RenewOperator.Request(**lease))
        if expect_expired:
            assert not current.renewed, 'paused renewals did not expire the lease'
        if not current.renewed:
            print('LEASE lost before', case, current.reason)
            renew.cancel()
            wait(lambda: drive.get('linked') and drive.get('state_age_s', math.inf) < .5
                 and not hub.armed and not hub.auto and hub.v == 0.
                 and drive.get('armed') is False and drive.get('motion_enabled') is False
                 and drive.get('ps4_active') is False and not drive.get('auto_locked')
                 and gateway.get('operator') and not gateway['operator']['owner_present']
                 and gateway['navigation']['state'] not in ('pending', 'active', 'canceling')
                 and not gateway['operator']['handoff_pending'], 'stopped and neutral')
            old = lease.copy()
            result = call('claim', ClaimOperator.Request(client_id=lease['client_id']))
            assert result.granted, result.reason
            lease['lease_id'] = result.lease_id
            renew.reset()
            stale = call('command', OperatorCommand.Request(
                **old, command_json=json.dumps(dict(type='drive_arm', requestId='expired-arm'))
            ))
            assert not stale.accepted and 'lease' in stale.reason
            assert not hub.armed and len(hub.motion) == before
            print('PASS stopped handoff, stale Arm rejected')

    def start_blocker():
        return gateway.get('health', {}).get('start_blocker')

    wait(lambda: start_blocker() == '', 'pre-Arm readiness')
    assert gateway['health']['execution_ready'] is False
    hardware_age = 3.
    wait(lambda: 'fresh hardware status' in (start_blocker() or ''), 'stale hardware')
    assert not hub.armed and not hub.motion
    hardware_age = 0.
    wait(lambda: start_blocker() == '', 'fresh hardware recovery')
    assert not hub.armed and not hub.motion
    print('PASS stale hardware blocks Start, fresh pre-Arm recovery without motion')

    for case in ['STOP', 'scan', 'odom', 'hub', 'restart', 'STOP', 'release_active']:
        print('CASE', case)
        before = len(hub.motion)
        confirm_owner(case, expect_expired=case == 'hub')
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = hub.x + 1.
        pose.pose.orientation.w = 1.
        goal.publish(pose)
        delay(1)
        drive.clear()
        wait(lambda: drive.get('linked') and drive.get('control_source') == 'rviz'
             and drive.get('ps4_active') is False and not drive.get('auto_locked'),
             'fresh RViz drive state before Arm')
        assert len(hub.motion) == before, 'motion before Start'
        wait(lambda: start_blocker() == '', 'ready before Start')
        if not drive.get('armed'):
            command('drive_arm')
        wait(lambda: drive.get('armed') and (gateway.get('drive_status') or {}).get('armed'),
             'ARM confirmed by gateway')
        command('set_drive_mode', mode='auto')
        wait(lambda: drive.get('auto_locked'), 'Auto')
        wait(lambda: gateway['health']['execution_ready'], 'Supervisor execution readiness')
        assert len(hub.motion) == before
        command('navigate_goal', x=pose.pose.position.x, y=0., yaw=0.)
        wait(lambda: len(hub.motion) >= before + 2, 'motion')
        wait(lambda: gateway['navigation']['state'] == 'active', 'active new goal')
        print('CMD', hub.motion[-2:])
        stop_count = len(hub.stops)
        if case == 'hub':
            session = hub.session
            hub.online = False
            delay(1.6)
            hub.online = True
            wait(lambda: hub.session > session, 'rejoin')
        elif case in ('scan', 'odom'):
            setattr(hub, case, False)
            # Cross the configured scan timeout (1 s). Odometry expires earlier.
            delay(1.6 if case == 'scan' else .8)
            setattr(hub, case, True)
        elif case == 'release_active':
            command('set_control_source', source='ps4')
        else:
            command('drive_disarm')
        wait(lambda: hub.v == 0. and not drive.get('auto_locked') and
             drive.get('linked'), 'zero motion and auto released')
        if case in ('STOP', 'restart', 'release_active'):
            wait(lambda: not hub.armed and not drive.get('armed'), 'operator disarm')
            assert len(hub.stops) > stop_count
        after = len(hub.motion)
        if case == 'odom':
            # Exercise real lease expiry while stopped, before the next fresh goal.
            renew.cancel()
        delay(4)
        assert after == len(hub.motion), 'motion resumed'
        terminal = gateway['navigation']['state']
        assert terminal in ('canceled', 'failed'), terminal
        print('TERMINAL', case, terminal, 'velocity', hub.v, 'motion count', after)
        assert all(auto and not ps4 and math.hypot(x, y) <= .301 and abs(w) <= 1.
                   for _, x, y, w, auto, ps4 in hub.motion)
        print('PASS', case, 'stopped, no restart')
    wait(lambda: drive.get('control_source') == 'ps4', 'return PS4')
    print('PASS release PS4')

    # Hold the source handoff at the non-neutral PS4 gate until the lease expires.
    # This is synthetic feedback only; the local fake hub never drives hardware.
    confirm_owner('PS4 handoff')
    hub.ps4_active = True
    wait(lambda: drive.get('ps4_active') is True, 'non-neutral PS4 feedback')
    stop_count, motion_count = len(hub.stops), len(hub.motion)
    token = submit('set_control_source', source='rviz')
    wait(lambda: len(hub.stops) > stop_count, 'switch requested STOP')
    assert token not in replies and hub.ps4
    renew.cancel()
    wait(lambda: token in replies, 'expired switch reply')
    assert replies[token]['ok'] is False, replies[token]
    request = ClaimOperator.Request(client_id='offline-rviz-recovery')
    assert not call('claim', request).granted, 'owner changed before neutral confirmation'
    hub.ps4_active = False
    wait(lambda: drive.get('ps4_active') is False, 'neutral PS4 feedback')
    expires_at = clock() + 8
    while not (replacement := call('claim', request)).granted:
        assert clock() < expires_at, replacement.reason
        delay(.1)
    assert hub.ps4 and not hub.armed and hub.v == 0. and len(hub.motion) == motion_count
    # The old token must not be able to arm after a replacement owner claims.
    stale = call('command', OperatorCommand.Request(
        **lease, command_json=json.dumps(dict(type='drive_arm', requestId='old-lease'))
    ))
    assert not stale.accepted
    assert call('release', ReleaseOperator.Request(
        client_id=request.client_id, lease_id=replacement.lease_id,
    )).accepted
    print('PASS lease expiry during source handoff; neutral required, new claim works')


def main():
    os.environ.update(ROS_DOMAIN_ID='167', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_LOCALHOST_ONLY='1')
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'CYCLONEDDS_URI',
                'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key, None)
    with tempfile.TemporaryDirectory() as tmp:
        secret = Path(tmp) / 'key'
        secret.write_text(secrets.token_hex(32))
        hub = Hub(secret.read_bytes())
        rclpy.init()
        node = rclpy.create_node('offline_single_goal')
        hub.thread.start()
        launch = subprocess.Popen([
            'ros2', 'launch', 'vehicle_bringup', 'robot_mapping.launch.py',
            'robot_host:=127.0.0.1', 'secret_file:=' + str(secret),
            'drive:=true', 'slam:=true', 'nav2:=true', 'rviz:=false',
            'mirror_scan:=false', 'mirror_scan_left_right:=true'])
        try:
            exercise(node, hub, launch)
        finally:
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=25)
            hub.done.set()
            hub.thread.join()
            hub.sock.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
