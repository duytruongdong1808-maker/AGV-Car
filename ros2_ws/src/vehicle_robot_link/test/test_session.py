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

"""Exercise the ROS-free drive session with a UDP robot on loopback."""

from contextlib import closing
import socket
from types import SimpleNamespace

import pytest

from vehicle_robot_link.drive_link import COMMAND, STATE, WELCOME, Kind, decode, encode
from vehicle_robot_link.session import DriveSession, PERIOD


SECRET = b'0123456789abcdef0123456789abcdef'
ROBOT_NONCE = bytes(range(0x80, 0x90))


class FakeRobot:
    """Speak the robot side of the protocol over a real datagram socket."""

    def __init__(self, listener):
        """Prepare a fake robot with a controllable monotonic clock."""
        self.listener = listener
        self.listener.bind(('127.0.0.1', 0))
        self.listener.settimeout(1)
        self.address = None
        self.session_id = 42
        self.seq = 1
        self.now = 0.0
        self.link = DriveSession(SECRET, listener.getsockname(), lambda: self.now)

    def read(self, kind):
        """Read and authenticate the bridge's next datagram."""
        packet, address = self.listener.recvfrom(256)
        self.address = address
        result = decode(SECRET, packet)
        assert result.kind == kind
        assert result.session_id == (0 if kind in (Kind.HELLO, Kind.JOIN) else self.session_id)
        return result

    def expect_quiet(self):
        """Check that no datagram is queued at the robot."""
        self.listener.setblocking(False)
        try:
            with pytest.raises(BlockingIOError):
                self.listener.recvfrom(256, socket.MSG_PEEK)
        finally:
            self.listener.settimeout(1)

    def send(self, kind, seq, payload, *, session_id=None, sender=None):
        """Send a packet with a controllable source, sequence and session."""
        socket_to_use = self.listener if sender is None else sender
        socket_to_use.sendto(encode(
            SECRET, kind, self.session_id if session_id is None else session_id, seq, payload,
        ), self.address)

    def welcome(self, nonce, *, session_id=None, sender=None, boot=123):
        """Send a WELCOME which echoes the selected nonce."""
        self.send(Kind.WELCOME, 1, WELCOME.pack(nonce, boot, 0.1, 0.3, 200, 1000),
                  session_id=session_id, sender=sender)

    def challenge(self, nonce, robot_nonce=ROBOT_NONCE, *, session_id=0, sender=None):
        """Send a CHALLENGE which echoes the given HELLO nonce."""
        self.send(Kind.CHALLENGE, 1, nonce + robot_nonce, session_id=session_id, sender=sender)

    def join(self, hello):
        """Challenge a HELLO and check the bridge answers with a matching JOIN."""
        self.challenge(hello.payload)
        assert self.link.tick() is None
        join = self.read(Kind.JOIN)
        assert (join.seq, join.payload) == (1, hello.payload + ROBOT_NONCE)

    def start(self):
        """Open an authenticated session and return the HELLO nonce."""
        assert self.link.tick() is None
        hello = self.read(Kind.HELLO)
        assert hello.seq == 1
        self.join(hello)
        self.welcome(hello.payload)
        return hello.payload

    def state(self, *, flags=2, last_cmd=0, boot=123, x=1.2, reason=0,
              sample_us=None, **overrides):
        """Send a STATE update, permitting test overrides of its sequence or session."""
        self.seq += 1
        seq = overrides.pop('seq', self.seq)
        payload = STATE.pack(boot, int(self.now * 1e6) if sample_us is None else sample_us,
                             last_cmd,
                             flags, reason, 12, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0)
        self.send(Kind.STATE, seq, payload, **overrides)


@pytest.fixture
def robot():
    """Provide one loopback peer and close both endpoints after each test."""
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as listener:
        peer = FakeRobot(listener)
        yield peer
        peer.link.close()


def test_bridge_publishes_v3_without_internal_timing_fields(robot):
    import json

    pytest.importorskip('rclpy')
    from vehicle_robot_link.drive_bridge import DriveBridge
    from vehicle_robot_link.navigation_readiness import DRIVE_STATE_FIELDS, valid_linked_drive_sample

    published = []
    bridge = SimpleNamespace(
        _link=robot.link,
        _status=SimpleNamespace(publish=lambda msg: published.append(json.loads(msg.data))),
        _shutdown_disarm=SimpleNamespace(publish=lambda msg: None),
    )
    DriveBridge._publish_status(bridge)
    assert published[-1].keys() == DRIVE_STATE_FIELDS
    assert not published[-1]['linked']

    robot.start()
    robot.state(flags=2 | 32 | 64 | 128)
    robot.link.tick()
    DriveBridge._publish_status(bridge)
    sample = published[-1]
    assert valid_linked_drive_sample(sample)
    assert sample['control_source'] == 'ps4'
    assert sample['ps4_connected']
    assert sample['state_age_s'] == robot.link.status()['state_capture_age_s']


def test_stop_burst_blocks_source_even_after_disarmed_feedback(robot):
    """A neutral state may arrive while the third STOP is still queued."""
    robot.start()
    robot.state(flags=194)
    robot.link.tick()
    assert robot.link.disarm()
    robot.read(Kind.STOP)
    for _ in range(3):
        assert robot.link.stop_burst_pending
        assert not robot.link.set_control_source('ps4')
        robot.expect_quiet()
        robot.now += PERIOD
        robot.state(flags=194)
        robot.link.tick()
        robot.read(Kind.STOP)
    assert not robot.link.stop_burst_pending
    assert robot.link.set_control_source('ps4')
    robot.read(Kind.SET_SOURCE)


@pytest.mark.parametrize('simulated', [False, True])
def test_drive_polling_tracks_elapsed_time_only_on_live_hardware(monkeypatch, simulated):
    """Keep feedback and lease timers running across host clock corrections."""
    rclpy = pytest.importorskip('rclpy')
    from rclpy.clock import ClockType
    from vehicle_robot_link import drive_bridge

    def inspect(node):
        expected = ClockType.ROS_TIME if simulated else ClockType.STEADY_TIME
        assert {timer.clock.clock_type for timer in node.timers} == {expected}
        assert node.get_clock().clock_type == ClockType.ROS_TIME

    monkeypatch.setattr(rclpy, 'spin', inspect)
    monkeypatch.setattr(drive_bridge, 'read_secret', lambda path: None)
    drive_bridge.main(['--ros-args', '-p', f'use_sim_time:={str(simulated).lower()}'])


def test_disabled_session_never_sends_without_a_secret(robot):
    """Keep the bridge unlinked and the UDP socket unused if no secret was loaded."""
    link = DriveSession(None, robot.listener.getsockname())
    assert link.tick() is None
    assert not link.status()['linked']
    assert not link.arm()
    assert not link.disarm()
    link.close()
    robot.expect_quiet()


def test_handshake_requires_nonce_and_enforces_session_and_sequences(robot):
    """Drop wrong peer, wrong nonce, wrong session, duplicate and reordered feedback."""
    robot.link.tick()
    hello = robot.read(Kind.HELLO)
    robot.join(hello)
    robot.welcome(b'a' * 16)
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as stranger:
        robot.welcome(hello.payload, sender=stranger)
    robot.state()
    assert robot.link.tick() is None
    assert not robot.link.status()['linked']

    robot.welcome(hello.payload)
    robot.state(session_id=99)
    assert robot.link.tick() is None
    robot.state()
    assert robot.link.tick().x == pytest.approx(1.2)
    assert robot.link.status()['linked']
    accepted_seq = robot.seq
    robot.state(seq=accepted_seq, x=9)
    robot.state(seq=accepted_seq - 1, x=9)
    assert robot.link.tick() is None


def test_stale_state_requires_new_hello_and_ignores_old_welcome(robot):
    """Retry after one second and require a fresh nonce and session."""
    first_nonce = robot.start()
    robot.state()
    assert robot.link.tick()
    robot.now = 0.99
    assert robot.link.tick() is None
    robot.expect_quiet()
    robot.now = 1.0
    robot.link.tick()
    next_hello = robot.read(Kind.HELLO)
    assert next_hello.payload != first_nonce
    assert not robot.link.status()['linked']
    assert robot.link.status()['state_age_s'] is None
    robot.welcome(first_nonce, session_id=99)
    robot.state()
    assert robot.link.tick() is None
    robot.session_id = 99
    robot.seq = 1
    robot.join(next_hello)
    robot.welcome(next_hello.payload)
    robot.state(x=2)
    assert robot.link.tick().x == 2


def test_join_answers_only_a_challenge_for_the_current_hello(robot):
    """Ignore challenges for another nonce or session, then JOIN without spending a CMD seq."""
    robot.link.tick()
    hello = robot.read(Kind.HELLO)
    robot.challenge(b'a' * 16)
    robot.challenge(hello.payload, session_id=7)
    robot.send(Kind.WELCOME, 1, bytes(32), session_id=0)
    assert robot.link.tick() is None
    robot.expect_quiet()
    robot.join(hello)
    robot.welcome(hello.payload)
    robot.state()
    robot.link.tick()
    assert robot.link.arm()
    robot.link.tick()
    assert robot.read(Kind.CMD).seq == 2


def test_arm_primes_zero_and_keepalive_never_repeats_stale_nonzero(robot):
    """Send ARM after a confirmed zero, then switch stale commands to zero."""
    robot.start()
    robot.state()
    robot.link.tick()
    assert robot.link.arm()
    robot.link.set_command(9.0, 0.0, 0.0)
    robot.link.tick()
    priming = robot.read(Kind.CMD)
    assert COMMAND.unpack(priming.payload) == (0.0, 0.0, 0.0, 0)
    robot.expect_quiet()
    robot.now = 0.05
    robot.state(last_cmd=priming.seq)
    robot.link.tick()
    robot.read(Kind.ARM)
    robot.now = 0.1
    robot.state(flags=3)
    robot.link.tick()
    assert COMMAND.unpack(robot.read(Kind.CMD).payload) == (0.0, 0.0, 0.0, 0)
    robot.link.set_command(0.1, -0.05, 0.3)
    for now in (0.15, 0.35, 0.36, 0.41, 0.46):
        robot.now = now
        robot.link.tick()
        command = COMMAND.unpack(robot.read(Kind.CMD).payload)
        expected = (0.1, -0.05, 0.3) if now <= 0.35 else (0.0, 0.0, 0.0)
        assert command == pytest.approx((*expected, 0))


def test_disarm_and_shutdown_send_four_sequenced_stop_packets(robot, monkeypatch):
    """Repeat STOP without emitting a cached command."""
    robot.start()
    robot.state(flags=3)
    robot.link.tick()
    previous = robot.read(Kind.CMD)
    assert robot.link.disarm()
    for _ in range(4):
        stop = robot.read(Kind.STOP)
        assert stop.seq == previous.seq + 1
        previous = stop
        robot.now += PERIOD
        robot.link.tick()
    robot.expect_quiet()
    pauses = []
    monkeypatch.setattr('vehicle_robot_link.session.time.sleep', pauses.append)
    robot.link.close()
    for _ in range(4):
        stop = robot.read(Kind.STOP)
        assert stop.seq == previous.seq + 1
        previous = stop
    assert pauses == [PERIOD] * 3
    robot.expect_quiet()


def test_state_loss_and_rtt_p95_use_recent_packets(robot):
    """Measure a third of STATE packets dropped and RTT from unique CMD echoes."""
    robot.start()
    robot.link.tick()
    previous = 0
    for step in range(1, 61):
        robot.now = step * PERIOD
        if step % 3:
            robot.state(flags=3, last_cmd=previous)
        robot.link.tick()
        latest = robot.read(Kind.CMD).seq
        # The last command before each gap is echoed two periods later.
        if step % 3:
            previous = latest
    status = robot.link.status()
    assert status['loss'] == pytest.approx(1 / 3)
    assert status['rtt_ms_p95'] == pytest.approx(100)
    assert 0.25 <= status['state_age_s'] < 0.45
    robot.now = 6.1
    status = robot.link.status()
    assert not status['linked']
    assert status['loss'] == 1.0
    assert status['rtt_ms_p95'] is None


def test_state_latency_is_zero_without_rtt_samples(robot):
    """Leave odometry time uncorrected before CMD echoes arrive."""
    robot.start()
    robot.link.tick()
    assert robot.link.state_latency_s() == 0.0


def test_state_latency_is_half_median_rtt(robot):
    """Estimate one-way delay from recent echoed commands."""
    robot.start()
    robot.state(flags=3)
    robot.link.tick()
    for rtt in (0.02, 0.04, 0.10):
        command = robot.read(Kind.CMD)
        robot.now += rtt
        robot.state(flags=3, last_cmd=command.seq)
        robot.link.tick()
    assert robot.link.state_latency_s() == pytest.approx(0.020)

    robot.now = 3.03
    assert robot.link.state_latency_s() == pytest.approx(0.035)
    robot.now = 3.17
    assert robot.link.state_latency_s() == 0.0


def test_delayed_first_firmware_sample_is_not_published_as_fresh_odom(robot):
    """A valid UDP STATE held past the capture bound is never returned as odometry."""
    robot.start()
    robot.state(flags=3)
    robot.now = 0.6
    assert robot.link.tick() is None
    assert robot.link.state_capture_age_s() == pytest.approx(0.851)
    assert robot.link.status()['state_age_s'] > 0.6


def test_duplicate_capture_timestamp_does_not_refresh_odometry(robot):
    """New authenticated packet sequences cannot make one old sensor sample fresh."""
    robot.start()
    robot.state(flags=3, sample_us=1000)
    assert robot.link.tick().odom_valid
    first_age = robot.link.status()['state_age_s']
    robot.now = 0.05
    robot.state(flags=3, sample_us=1000)
    assert robot.link.tick() is None
    assert robot.link.status()['state_age_s'] > first_age


def test_firmware_capture_counter_wrap_is_accepted(robot):
    """The unsigned firmware micros counter may cross its 32-bit wrap once."""
    robot.start()
    robot.state(flags=3, sample_us=0xFFFFFFF0)
    assert robot.link.tick().odom_valid
    robot.now = 0.05
    robot.state(flags=3, sample_us=0x20)
    sample = robot.link.tick()
    assert sample is not None and sample.odom_valid


def test_feedback_between_command_ticks_preserves_fresh_odom_and_command_rate(robot):
    """A STATE just after a tick need not wait for the next 50 ms slot."""
    robot.start()
    robot.state()
    assert robot.link.tick()
    robot.now = 0.01
    robot.state(flags=3, x=2.0)
    assert robot.link.poll_feedback().x == 2.0
    robot.expect_quiet()
    robot.now = 0.02
    assert robot.link.poll_feedback() is None
    robot.state(flags=3, sample_us=10000)
    assert robot.link.poll_feedback() is None
    robot.expect_quiet()
    robot.now = PERIOD
    assert robot.link.tick() is None
    robot.read(Kind.CMD)
    robot.expect_quiet()


def test_disarmed_clock_uncertainty_renews_session_before_odom_expires(robot):
    """A stationary mapping session can refresh its time anchor without arming."""
    first_nonce = robot.start()
    robot.state()
    assert robot.link.tick()
    for step in range(1, 241):
        robot.now = 0.5 * step
        robot.state()
        if robot.link.tick() is None:
            break
    assert 60.0 <= robot.now < 120.0
    hello = robot.read(Kind.HELLO)
    assert hello.payload != first_nonce
    assert not robot.link.status()['linked']
    robot.join(hello)
    robot.session_id = 43
    robot.welcome(hello.payload)
    robot.state()
    assert robot.link.tick()
    assert robot.link.status()['linked']
    assert not robot.link.status()['armed']
    robot.expect_quiet()


def test_disarmed_stale_first_anchor_rejoins_early_without_accepting_stale_odom(robot):
    """Recover mapping promptly if fresh packets inherit a stale JOIN anchor."""
    first_nonce = robot.start()
    for step in range(6, 33):
        robot.now = step / 10
        robot.state()
        assert robot.link.tick() is None
        if not robot.link.status()['linked']:
            break
    assert 2.6 <= robot.now <= 3.2
    hello = robot.read(Kind.HELLO)
    assert hello.payload != first_nonce
    robot.join(hello)
    robot.session_id = 43
    robot.welcome(hello.payload)
    robot.state()
    assert robot.link.tick().odom_valid
    assert not robot.link.status()['armed']
    robot.expect_quiet()


def test_mapping_reanchor_does_not_replace_session_during_ps4_motion(robot):
    """A stale time anchor cannot trigger a reconnect during manual motion."""
    robot.start()
    for step in range(6, 34):
        robot.now = step / 10
        robot.state(flags=2 | 4 | 32)
        assert robot.link.tick() is None
        assert robot.link.status()['linked']
    robot.expect_quiet()


def test_autonomous_lease_disarms_when_capture_age_expires(robot):
    """Stale acquisition proof stops Auto and fresh packets do not resume it."""
    robot.start()
    robot.state(flags=3)
    assert robot.link.tick().odom_valid
    robot.read(Kind.CMD)
    robot.link.set_auto(True)
    robot.link.set_command(0.2, 0.0, 0.0)
    robot.link.tick()
    command = robot.read(Kind.CMD)
    assert COMMAND.unpack(command.payload)[0] == pytest.approx(0.2)

    robot.now = 0.6
    robot.link.tick()
    assert robot.read(Kind.STOP)
    assert not robot.link._auto
    robot.state(flags=3, sample_us=600000)
    robot.link.tick()
    assert not robot.link._auto


@pytest.fixture
def publish_odometry(robot):
    """Capture odometry and TF from a bridge using a controlled ROS clock."""
    pytest.importorskip('rclpy')
    from rclpy.clock import ClockType
    from rclpy.time import Time

    from vehicle_robot_link.drive_bridge import DriveBridge

    odometry, transforms = [], []
    bridge = SimpleNamespace(
        _link=robot.link,
        _last_odom_times=None,
        _odometry=SimpleNamespace(publish=odometry.append),
        _tf=SimpleNamespace(sendTransform=transforms.append),
    )

    def publish(sample, now_ns):
        now = Time(nanoseconds=now_ns, clock_type=ClockType.ROS_TIME)
        bridge.get_clock = lambda: SimpleNamespace(now=lambda: now)
        DriveBridge._publish_odometry(bridge, sample)
        return odometry.pop(), transforms.pop()

    return publish


def test_odometry_and_tf_share_latency_corrected_stamp_and_covariance(robot, publish_odometry):
    """Publish measured planar uncertainty and use the same acquisition time for TF."""
    robot.start()
    robot.state(flags=3)
    robot.link.tick()
    command = robot.read(Kind.CMD)
    robot.now = 0.04
    robot.state(flags=3, last_cmd=command.seq)
    sample = robot.link.tick()

    message, transform = publish_odometry(sample, 12_000_000_000)
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (11, 980_000_000)
    assert transform.header.stamp == message.header.stamp
    assert list(message.pose.covariance[::7]) == [0.05, 0.05, 1e6, 1e6, 1e6, 0.1]
    assert list(message.twist.covariance[::7]) == [0.1, 0.1, 1e6, 1e6, 1e6, 0.2]


@pytest.mark.parametrize('next_now_ns, next_stamp', [
    (12_010_000_000, (12, 1)),
    (12_000_000_000, (12, 0)),
    (1_000_000, (0, 0)),
])
def test_odometry_stamp_bounds_with_latency_change(
    robot, publish_odometry, next_now_ns, next_stamp,
):
    """Keep timestamps valid as RTT increases and the ROS clock advances, pauses or resets."""
    robot.start()
    robot.state(flags=3)
    message, _ = publish_odometry(robot.link.tick(), 12_000_000_000)
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (12, 0)

    command = robot.read(Kind.CMD)
    robot.now = 0.1
    robot.state(flags=3, last_cmd=command.seq)
    message, transform = publish_odometry(robot.link.tick(), next_now_ns)
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == next_stamp
    assert transform.header.stamp == message.header.stamp


@pytest.mark.parametrize('invalid', [0.0, -0.1, float('inf'), float('nan')])
def test_planar_covariance_rejects_invalid_variances(invalid):
    """Reject zero, negative and nonfinite uncertainty values."""
    from vehicle_robot_link.odometry_covariance import planar_covariance

    with pytest.raises(ValueError, match='three finite positive numbers'):
        planar_covariance([0.05, invalid, 0.1])


def test_boot_change_discards_old_odom_and_command(robot):
    """Use the new boot's pose and discard old samples and command state."""
    robot.start()
    robot.state(flags=3, x=4)
    assert robot.link.tick().x == 4
    robot.read(Kind.CMD)
    robot.link.set_command(0.1, 0.0, 0.0)

    robot.now = 0.05
    robot.state(boot=124, flags=0, x=0)
    assert robot.link.tick() is None
    hello = robot.read(Kind.HELLO)
    assert robot.link.status()['boot_id'] is None
    assert robot.link.state_capture_age_s() is None
    assert robot.link.status()['rtt_ms_p95'] is None
    robot.join(hello)
    robot.welcome(hello.payload, boot=124)
    robot.now = 0.1
    robot.state(boot=124, flags=3, x=0, sample_us=100000)
    assert robot.link.tick().x == 0
    assert COMMAND.unpack(robot.read(Kind.CMD).payload) == (0.0, 0.0, 0.0, 0)


def test_auto_flag_applies_to_fresh_and_zero_keepalives_only_while_armed(robot):
    robot.start()
    robot.state()
    robot.link.tick()
    robot.link.set_auto(True)
    assert robot.link.arm()
    robot.link.tick()
    assert robot.read(Kind.CMD).payload == bytes(16)
    robot.state(flags=3)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12:] == b'\x01\x00\x00\x00'
    robot.link.set_command(0.1, -0.05, 0.3)
    robot.link.tick()
    payload = robot.read(Kind.CMD).payload
    assert COMMAND.unpack(payload) == pytest.approx((0.1, -0.05, 0.3, 1))
    robot.now = 0.3
    robot.state(flags=3, sample_us=300000)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload == bytes(12) + b'\x01\x00\x00\x00'
    robot.link.set_auto(False)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload == bytes(16)


@pytest.mark.parametrize('event', ['disarm', 'feedback_disarm', 'timeout', 'boot'])
def test_auto_does_not_survive_disarm_or_session_reset(robot, event):
    robot.start()
    robot.state(flags=19)
    robot.link.tick()
    robot.read(Kind.CMD)
    robot.link.set_auto(True)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12] == 1
    if event == 'disarm':
        assert robot.link.disarm()
        robot.read(Kind.STOP)
        for _ in range(3):
            robot.link.tick()
            robot.read(Kind.STOP)
    elif event == 'timeout':
        robot.now = 1.0
        robot.link.tick()
        hello = robot.read(Kind.HELLO)
        assert not robot.link.status()['auto_locked']
        robot.join(hello)
        robot.welcome(hello.payload)
    elif event == 'boot':
        robot.state(flags=3, boot=124)
        robot.link.tick()
        assert robot.read(Kind.HELLO)
        assert not robot.link.status()['auto_locked']
        return
    robot.state(flags=2)
    robot.link.tick()
    robot.state(flags=3)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12:] == bytes(4)


def test_status_reports_v3_source_and_ps4_state(robot):
    assert robot.link.status()['version'] == 3
    assert robot.link.status()['auto_locked'] is False
    assert robot.link.status()['control_source'] == 'unavailable'
    assert robot.link.status()['ps4_receiver_ready'] is None
    robot.start()
    robot.state(flags=19)
    robot.link.tick()
    robot.read(Kind.CMD)
    assert robot.link.status()['auto_locked'] is True
    robot.state(flags=2, reason=10)
    robot.link.tick()
    assert robot.link.status()['stop_reason'] == 'ps4_estop'
    assert robot.link.status()['auto_locked'] is False


@pytest.mark.parametrize('reason, name', [(12, 'battery_low'), (13, 'proximity_stop')])
def test_status_decodes_battery_and_proximity_reasons(robot, reason, name):
    robot.start()
    robot.state(flags=2, reason=reason)
    robot.link.tick()
    assert robot.link.status()['stop_reason'] == name


def test_status_decodes_odom_fault_from_firmware_reason_11(robot):
    robot.start()
    robot.state(flags=2, reason=11)
    robot.link.tick()
    assert robot.link.status()['stop_reason'] == 'odom_fault'


def test_odom_required_sets_flag_bit_1_only_while_armed_and_combines_with_auto(robot):
    robot.start()
    robot.state()
    robot.link.tick()
    robot.link.set_odom_required(True)
    assert robot.link.arm()
    robot.link.tick()
    assert robot.read(Kind.CMD).payload == bytes(16)  # not armed yet: no flags
    robot.state(flags=3)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12:] == b'\x02\x00\x00\x00'
    robot.link.set_auto(True)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12] == 3
    robot.link.set_auto(False)
    robot.link.set_odom_required(False)
    robot.link.tick()
    assert robot.read(Kind.CMD).payload[12] == 0


def test_disarm_evidence_is_bound_to_a_post_fault_handshake(robot):
    robot.start()
    robot.state(flags=3)
    robot.link.tick()
    robot.read(Kind.CMD)
    assert robot.link.confirm_fault_disarm(1) == 0.0
    assert not robot.link.arm()
    robot.read(Kind.STOP)

    # A valid but pre-barrier disarmed STATE from the old session is insufficient.
    robot.state(flags=2, reason=6)
    for _ in range(3):
        robot.now += PERIOD
        robot.link.tick()
        robot.read(Kind.STOP)
    assert robot.link.confirm_fault_disarm(1) == 0.0
    hello = robot.read(Kind.HELLO)
    robot.join(hello)
    robot.session_id = 43
    robot.welcome(hello.payload, session_id=43)
    robot.state(flags=2, reason=7)  # firmware masks an obsolete snapshot
    robot.link.tick()
    assert robot.link.confirm_fault_disarm(1) == 0.0
    robot.read(Kind.STOP)
    robot.state(flags=2, reason=8)  # stale control snapshot
    robot.link.tick()
    assert robot.link.confirm_fault_disarm(1) == 0.0
    robot.state(flags=2, reason=6)
    robot.link.tick()
    assert robot.link.confirm_fault_disarm(1) > robot.now
    assert robot.link.confirm_fault_disarm(2) == 0.0
    assert robot.link.confirm_fault_disarm(1) == 0.0
