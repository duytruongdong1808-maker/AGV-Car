#!/usr/bin/env python3
"""Measure commanded mecanum motion over stamped Gazebo odometry windows."""

from collections import deque
from dataclasses import dataclass
from itertools import pairwise
import math
import os
import signal
import time


NANOSECONDS = 1_000_000_000
WINDOW_NS = 4 * NANOSECONDS
# Gazebo ground truth publishes at 50 Hz. Allow jitter and dropped messages,
# but reject gaps and wheel endpoints that no longer describe the same window.
MAX_TRUTH_GAP_NS = NANOSECONDS // 4
MAX_WHEEL_SKEW_NS = NANOSECONDS // 10


@dataclass(frozen=True)
class PoseSample:
    stamp_ns: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class MotionCase:
    name: str
    command: tuple[float, float, float]
    limits: dict[str, tuple[float, float]]
    description: str


CASES = (
    MotionCase('1 forward vx=+0.30', (0.30, 0.0, 0.0),
               {'vx': (0.225, 0.375), 'vy': (-0.030, 0.030), 'wz': (-0.060, 0.060)},
               'forward traction, no lateral drift or yaw'),
    MotionCase('2 strafe  vy=+0.30', (0.0, 0.30, 0.0),
               {'vx': (-0.040, 0.040), 'vy': (0.195, 0.375), 'wz': (-0.060, 0.060)},
               'left strafe: passive inclined rollers allow lateral motion'),
    MotionCase('3 strafe  vy=-0.30', (0.0, -0.30, 0.0),
               {'vx': (-0.040, 0.040), 'vy': (-0.375, -0.195), 'wz': (-0.060, 0.060)},
               'right strafe, signed: catches inverted roller handedness'),
    MotionCase('4 yaw     wz=+0.50', (0.0, 0.0, 0.50),
               {'vx': (-0.050, 0.050), 'vy': (-0.050, 0.050), 'wz': (0.325, 0.650)},
               'rotation in place, signed'),
    MotionCase('5 yaw     wz=-0.50', (0.0, 0.0, -0.50),
               {'vx': (-0.050, 0.050), 'vy': (-0.050, 0.050), 'wz': (-0.650, -0.325)},
               'rotation the other way'),
    MotionCase('6 combo   vx=vy=0.20', (0.20, 0.20, 0.0),
               {'vx': (0.130, math.inf), 'vy': (0.110, math.inf),
                'wz': (-0.060, 0.060), 'ratio': (0.50, 2.20)},
               'diagonal, and wheel odometry must stay within a slip factor of reality'),
)


def pose_sample(message):
    stamp = message.header.stamp
    pose = message.pose.pose
    q = pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    yaw = math.nan
    if math.isclose(norm, 1.0, abs_tol=0.001):
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return PoseSample(stamp.sec * NANOSECONDS + stamp.nanosec, pose.position.x, pose.position.y, yaw)


def require_sample(sample, source):
    if sample is None:
        raise ValueError(f'missing {source} sample')
    if sample.stamp_ns <= 0 or not all(math.isfinite(value) for value in (sample.x, sample.y, sample.yaw)):
        raise ValueError(f'invalid {source} sample')


def require_pair(truth, wheel):
    require_sample(truth, 'ground truth')
    require_sample(wheel, 'wheel odometry')
    skew = abs(truth.stamp_ns - wheel.stamp_ns)
    if skew > MAX_WHEEL_SKEW_NS:
        raise ValueError(f'stale wheel odometry pair (stamp difference {skew / NANOSECONDS:.3f}s)')


def matching_wheel_sample(truth, history):
    closest = min(history, key=lambda sample: abs(sample.stamp_ns - truth.stamp_ns), default=None)
    if closest is None or abs(closest.stamp_ns - truth.stamp_ns) > MAX_WHEEL_SKEW_NS:
        return None
    return closest


def body_velocity(start, end, dt):
    dx, dy = end.x - start.x, end.y - start.y
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    return (dx * c + dy * s) / dt, (-dx * s + dy * c) / dt


def evaluate_motion(case, truth, wheel_start, wheel_end):
    if not truth:
        raise ValueError('missing ground truth samples')
    start, end = truth[0], truth[-1]
    require_pair(start, wheel_start)
    require_pair(end, wheel_end)
    elapsed_ns = end.stamp_ns - start.stamp_ns
    if elapsed_ns < WINDOW_NS:
        raise ValueError('ground truth stamps did not span the measurement window')
    yaw_change = 0.0
    for before, after in pairwise(truth):
        require_sample(after, 'ground truth')
        gap = after.stamp_ns - before.stamp_ns
        if not 0 < gap <= MAX_TRUTH_GAP_NS:
            raise ValueError(f'ground truth stamp gap {gap / NANOSECONDS:.3f}s')
        yaw_change += math.remainder(after.yaw - before.yaw, math.tau)

    dt = elapsed_ns / NANOSECONDS
    wheel_dt = (wheel_end.stamp_ns - wheel_start.stamp_ns) / NANOSECONDS
    if wheel_dt <= 0:
        raise ValueError('wheel odometry stamps did not advance')
    vx, vy = body_velocity(start, end, dt)
    wz = yaw_change / dt
    wheel_vx, wheel_vy = body_velocity(wheel_start, wheel_end, wheel_dt)
    speed = math.hypot(vx, vy)
    ratio = math.hypot(wheel_vx, wheel_vy) / speed if speed > 0.02 else math.inf
    values = {'vx': vx, 'vy': vy, 'wz': wz, 'ratio': ratio}
    passed = all(low <= values[key] <= high for key, (low, high) in case.limits.items())
    detail = (f'dt={dt:.2f}s vx={vx:+.3f} vy={vy:+.3f} wz={wz:+.3f} | '
              f'odom vx={wheel_vx:+.3f} vy={wheel_vy:+.3f}')
    if 'ratio' in case.limits:
        detail += f' speed ratio={ratio:.3f}'
    return passed, detail


def main():
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    try:
        spinup = float(os.environ.get('SPINUP') or '5.0')
        if spinup < 0.0 or not math.isfinite(spinup):
            raise ValueError
    except ValueError:
        print('SPINUP must be a finite, nonnegative number of simulation seconds', flush=True)
        return 2
    spinup_ns = round(spinup * NANOSECONDS)

    class MotionValidator(Node):
        def __init__(self):
            super().__init__('mecanum_motion_validator')
            self.truth = self.reference = self.truth_samples = None
            self.wheel_history = deque(maxlen=256)
            self.publisher = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
            self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_wheel, qos_profile_sensor_data)
            self.create_subscription(TwistStamped, '/mecanum_drive_controller/reference',
                                     self.on_reference, qos_profile_sensor_data)

        def on_truth(self, message):
            self.truth = pose_sample(message)
            if self.truth_samples is not None:
                self.truth_samples.append(self.truth)

        def on_wheel(self, message):
            self.wheel_history.append(pose_sample(message))

        def on_reference(self, message):
            self.reference = (message.twist.linear.x, message.twist.linear.y, message.twist.angular.z)

        def drive_until(self, command, ready, timeout, waiting_for):
            deadline = time.monotonic() + timeout
            next_publish = 0.0
            while not ready():
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError(f'timed out waiting for {waiting_for}')
                if now >= next_publish:
                    self.publisher.publish(command)
                    next_publish = now + 0.05
                rclpy.spin_once(self, timeout_sec=0.02)

        def stop(self):
            stop_at = time.monotonic() + 1.0
            self.drive_until(Twist(), lambda: time.monotonic() >= stop_at, 2.0, 'stop command')

        def wheel_at(self, truth, command):
            # ROS may deliver the two odometry streams out of order. Look up the
            # sample by simulation stamp and allow a short wait for delivery.
            self.drive_until(command,
                             lambda: matching_wheel_sample(truth, self.wheel_history) is not None,
                             2.0, 'a wheel sample matching the ground truth stamp')
            return matching_wheel_sample(truth, self.wheel_history)

        def measure(self, case):
            command = Twist()
            command.linear.x, command.linear.y, command.angular.z = case.command
            self.reference = None
            self.drive_until(command, lambda: self.reference is not None and
                             math.dist(self.reference, case.command) <= 0.001, 15.0,
                             'the controller to receive the teleop command')
            spinup_end = self.truth.stamp_ns + spinup_ns
            self.drive_until(command, lambda: self.truth.stamp_ns >= spinup_end, 45.0,
                             'ground truth to advance during spinup')
            start = self.truth
            truth_samples = [start]
            self.truth_samples = truth_samples
            try:
                wheel_start = self.wheel_at(start, command)
                self.drive_until(command, lambda: self.truth.stamp_ns >= start.stamp_ns + WINDOW_NS,
                                 45.0, 'ground truth to complete the measurement window')
            finally:
                self.truth_samples = None
            wheel_end = self.wheel_at(truth_samples[-1], command)
            return evaluate_motion(case, truth_samples, wheel_start, wheel_end)

    def terminate(signum, _frame):
        raise SystemExit(128 + signum)

    # Keep the ROS context alive long enough to publish zero on interruption.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, terminate)
    validator = MotionValidator()
    failures = 0
    print('=== mecanum motion acceptance (ground truth: /ground_truth/odom stamps) ===', flush=True)
    print('    velocities in m/s and rad/s over simulated time; yaw accumulated unwrapped', flush=True)
    try:
        validator.drive_until(Twist(), lambda: validator.truth is not None and validator.wheel_history,
                              45.0, 'ground truth and wheel odometry samples')
        for case in CASES:
            try:
                passed, detail = validator.measure(case)
            except (TimeoutError, ValueError) as exc:
                passed, detail = False, str(exc)
            verdict = 'PASS' if passed else 'FAIL'
            print(f'[{verdict}] {case.name:<22} {detail}\n         {case.description}', flush=True)
            failures += not passed
            if case is not CASES[-1]:
                validator.stop()
    except TimeoutError as exc:
        print(f'[FAIL] {exc}', flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        try:
            validator.stop()
        finally:
            validator.destroy_node()
            rclpy.shutdown()
    print(f'{failures} CASE(S) FAILED' if failures else 'ALL CASES PASS', flush=True)
    return failures


if __name__ == '__main__':
    raise SystemExit(main())
