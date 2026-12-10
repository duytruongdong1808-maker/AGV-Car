#!/usr/bin/env python3
"""Exercise fail-closed navigation with disrupted scan or TF input in Gazebo."""

from collections import deque
import math
import os
from pathlib import Path
import sys
import time

from validate_minimal_nav import (
    Acceptance, ClaimOperator, CLIENT, LaserScan, Odometry, qos_profile_sensor_data, rclpy,
    TERMINAL, TFMessage,
)


def claim_operator(node):
    job = node.claim.call_async(ClaimOperator.Request(client_id=CLIENT))
    node.until(job.done, 5, 'claim')
    answer = job.result()
    if not answer.granted or not answer.lease_id:
        raise RuntimeError(f'simulation operator claim failed: {answer.reason}')
    node.lease, node.renew_at = answer.lease_id, time.monotonic()


class SensorFaultAcceptance(Acceptance):
    def __init__(self, log, case):
        super().__init__(log)
        self.case = case
        self.fault = None
        self.upstream_count = self.forwarded_count = 0
        self.scan_relay = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, '/audit/scan_upstream', self.relay, qos_profile_sensor_data,
        )

    def relay(self, message):
        self.upstream_count += 1
        if self.fault == 'drop':
            return
        if self.fault == 'tf-skew':
            # Preserve the frame; simulate the observed scan-ahead-of-TF mismatch.
            stamp = self.stamp_ns(message.header.stamp) + 940_000_000
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        self.scan_relay.publish(message)
        self.forwarded_count += 1

    def run(self):
        self.until(
            lambda: self.state.get('mode') == 'simulation' and self.state.get('valid')
            and self.state.get('pose') and self.truth and self.forwarded_count >= 3
            and self.state['health'].get('controller')
            and self.state['health'].get('nav2_unready') == []
            and self.claim.service_is_ready() and self.renew.service_is_ready()
            and self.command.service_is_ready(), 110, 'Gazebo live SLAM and operator ready',
        )
        if [p.node_name for p in self.get_publishers_info_by_topic('/scan')] != [self.get_name()]:
            raise RuntimeError('the isolated relay must be the only /scan publisher')
        claim_operator(self)

        self.start_goal(self.case, 1.65)
        self.until(lambda: self.cmd is not None and self.cmd > 0.05
                   and self.truth[3] > 0.05, 6, 'moving before fault')
        pose, started = self.truth, time.monotonic()
        old_in, old_out = self.upstream_count, self.forwarded_count
        self.fault = self.case
        self.record('fault_injected', mode=self.case, x=pose[0], y=pose[1])
        result = self.until(
            lambda: self.mission_state(self.case, TERMINAL), 10, 'sensor fault terminal',
        )
        self.record('terminal', mode=self.case, mission=result, delay_s=time.monotonic()-started)
        if result['state'] not in {'blocked', 'fault', 'canceled'} or result['resumeAllowed']:
            raise RuntimeError(f'unsafe mission result: {result}')
        self.stopped('while sensor fault active', dwell=2.0)
        upstream = self.upstream_count - old_in
        forwarded = self.forwarded_count - old_out
        if upstream < 3 or forwarded != (0 if self.case == 'drop' else upstream):
            raise RuntimeError(f'fault was not exercised: {upstream=} {forwarded=}')
        self.record('fault_counts', mode=self.case, upstream=upstream, forwarded=forwarded)
        self.fault = None
        old_out = self.forwarded_count
        self.stopped('after sensor recovery', dwell=4.0)
        scans = self.forwarded_count - old_out
        if scans < 5 or not self.mission_state(self.case, TERMINAL):
            raise RuntimeError('fresh scans did not return, or the old mission did not stay terminal')
        self.record('recovery', mode=self.case, scans=scans,
                    travel_m=math.dist(pose[:2], self.truth[:2]))
        print(f'[PASS] {self.case}: terminal, zero command, stationary after scan recovery')


class TfDelayAcceptance(Acceptance):
    EDGE = ('odom', 'base_footprint')
    DELAY_NS = 940_000_000

    def __init__(self, log):
        super().__init__(log)
        self.phase = 'baseline'
        self.queue = deque()
        self.sent = {}
        self.delays = {phase: [] for phase in ('baseline', 'fault', 'recovery')}
        self.odom_sample = None
        self.injected = None
        self.stop = None
        self.path_m = 0.0
        self.stationary_at = None
        self.tf_relay = self.create_publisher(TFMessage, '/tf', 100)
        self.create_subscription(TFMessage, '/audit/tf_upstream', self.relay, 100)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def relay(self, message):
        for tf in message.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != self.EDGE:
                raise RuntimeError(f'unexpected edge on isolated TF source: {tf}')
            if self.clock_sample is not None:
                received = self.clock_sample['stamp_ns']
                self.queue.append((received, tf))

    def on_tf(self, message):
        super().on_tf(message)
        for tf in message.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != self.EDGE:
                continue
            stamp = self.stamp_ns(tf.header.stamp)
            sent = self.sent.pop(stamp, None)
            if sent is None or sent[2] != tf:
                raise RuntimeError(f'unexpected or modified transform on consumer /tf: {stamp}')
            phase, received, _ = sent
            now = self.clock_sample['stamp_ns']
            delay = (now - received) / 1e9
            self.delays[phase].append(delay)
            if len(self.delays[phase]) == 1:
                scan_stamp = self.scan_sample['stamp_ns'] if self.scan_sample else None
                self.record('tf_received', phase=phase, stamp_ns=stamp,
                            source_receive_ns=received, consumer_receive_ns=now, delay_s=delay,
                            scan_stamp_ns=scan_stamp)

    def on_odom(self, message):
        self.odom_sample = self.timing_sample(
            self.odom_sample, self.stamp_ns(message.header.stamp), time.monotonic())

    def on_truth(self, message):
        previous = self.truth
        super().on_truth(message)
        if self.injected is None:
            return
        self.path_m += math.dist(previous[:2], self.truth[:2])
        if self.truth[3] >= 0.035:
            self.stop = None
        elif self.stop is None:
            pose, sim_ns, wall = self.injected
            self.stop = dict(
                sim_s=(self.stamp_ns(message.header.stamp) - sim_ns) / 1e9,
                wall_s=time.monotonic() - wall,
                path_m=self.path_m,
                displacement_m=math.dist(pose[:2], self.truth[:2]),
            )
            self.record('stop_sample', **self.stop)

    def tick(self):
        super().tick()
        if self.stationary_at is not None and (
                self.truth[3] >= 0.035 or self.cmd > 1e-5
                or math.dist(self.truth[:2], self.stationary_at) > 0.04):
            raise RuntimeError(f'robot moved after verified standstill during {self.phase}')
        delay = self.DELAY_NS if self.phase == 'fault' else 0
        while self.queue and self.clock_sample['stamp_ns'] >= self.queue[0][0] + delay:
            received, tf = self.queue.popleft()
            self.sent[self.stamp_ns(tf.header.stamp)] = (self.phase, received, tf)
            self.tf_relay.publish(TFMessage(transforms=[tf]))

    def assert_live_inputs(self, before):
        for topic, previous, sample in zip(
                ('/scan', '/odom'), before, (self.scan_sample, self.odom_sample)):
            age = (self.clock_sample['stamp_ns'] - sample['stamp_ns']) / 1e9
            count = sample['count'] - previous['count']
            self.record('input', topic=topic, phase=self.phase, count=count,
                        stamp_ns=sample['stamp_ns'], age_s=age)
            if count < 5 or sample['stamp_ns'] <= previous['stamp_ns'] or not -0.1 <= age <= 0.3:
                raise RuntimeError(f'{topic} was not live with current stamps during {self.phase}')

    def run(self):
        self.until(
            lambda: self.state.get('mode') == 'simulation' and self.state.get('valid')
            and self.state.get('pose') and self.truth and self.scan_sample and self.odom_sample
            and len(self.delays['baseline']) >= 5 and self.state['health'].get('controller')
            and self.state['health'].get('nav2_unready') == []
            and self.claim.service_is_ready() and self.renew.service_is_ready()
            and self.command.service_is_ready(), 110, 'Gazebo live SLAM and operator ready',
        )
        for topic, name in (
                ('/scan', 'scan_footprint_filter'), ('/odom', 'simulated_two_encoder_odometry'),
                ('/audit/tf_upstream', 'simulated_two_encoder_odometry')):
            publishers = [p.node_name for p in self.get_publishers_info_by_topic(topic)]
            self.record('publisher', topic=topic, nodes=publishers)
            if publishers != [name]:
                raise RuntimeError(f'unexpected publisher on {topic}: {publishers}')
        claim_operator(self)

        goal = 'tf-delay'
        self.start_goal(goal, 1.65)
        self.until(lambda: self.cmd is not None and self.cmd > 0.05
                   and self.truth[3] > 0.05, 6, 'moving before TF fault')
        self.injected = (self.truth, self.clock_sample['stamp_ns'], time.monotonic())
        inputs = (self.scan_sample, self.odom_sample)
        self.phase = 'fault'
        self.record('fault_injected', x=self.truth[0], y=self.truth[1],
                    clock_ns=self.injected[1], delay_ns=self.DELAY_NS)
        result = self.until(lambda: self.mission_state(goal, TERMINAL), 12, 'TF fault terminal')
        self.record('terminal', mission=result, delay_s=time.monotonic() - self.injected[2])
        if result['state'] not in {'blocked', 'fault', 'canceled'} or result['resumeAllowed']:
            raise RuntimeError(f'unsafe mission result: {result}')
        self.stopped('while TF delay active', dwell=2.0)
        self.stationary_at = self.truth[:2]
        self.until(lambda: len(self.delays['fault']) >= 5, 8, 'delayed TF received on /tf')
        self.assert_live_inputs(inputs)
        self.record('standstill', **self.stop)

        # Drop the delayed backlog so recovery delivers the next current transform.
        self.queue.clear()
        self.phase = 'recovery'
        self.record('fault_cleared', clock_ns=self.clock_sample['stamp_ns'])
        inputs = (self.scan_sample, self.odom_sample)
        self.stopped('after TF recovery', dwell=4.0)
        self.assert_live_inputs(inputs)
        result = self.mission_state(goal, TERMINAL)
        if not result or result['state'] not in {'blocked', 'fault', 'canceled'} or result['resumeAllowed']:
            raise RuntimeError(f'old mission became resumable after TF recovery: {result}')
        for phase, lower, upper in (
                ('baseline', 0.0, 0.15), ('fault', 0.94, 1.09), ('recovery', 0.0, 0.15)):
            delays = self.delays[phase]
            self.record('tf_delay', phase=phase, samples=len(delays),
                        min_s=min(delays, default=None), max_s=max(delays, default=None))
            if len(delays) < 5 or min(delays) < lower or max(delays) > upper:
                raise RuntimeError(f'TF delay outside expected range during {phase}')
        print(f'[PASS] tf-delay: sustained standstill {self.stop}, no restart after TF recovery')


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '187'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.environ.get('GZ_PARTITION', '').startswith('agv_minimal_nav_')):
        raise SystemExit('refusing to run outside isolated Gazebo acceptance')
    case, target = sys.argv[1:]
    if case not in {'drop', 'tf-skew', 'tf-delay'}:
        raise SystemExit(f'unknown sensor case: {case}')
    rclpy.init(args=[])
    with Path(target).open('w', encoding='utf-8') as log:
        node = TfDelayAcceptance(log) if case == 'tf-delay' else SensorFaultAcceptance(log, case)
        try:
            node.run()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
