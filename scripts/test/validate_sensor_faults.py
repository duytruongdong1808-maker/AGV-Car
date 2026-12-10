#!/usr/bin/env python3
"""Exercise fail-closed navigation with disrupted scan input in Gazebo."""

import math
import os
from pathlib import Path
import sys
import time

from validate_minimal_nav import (
    Acceptance, ClaimOperator, CLIENT, LaserScan, qos_profile_sensor_data, rclpy, TERMINAL,
)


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
        job = self.claim.call_async(ClaimOperator.Request(client_id=CLIENT))
        self.until(job.done, 5, 'claim')
        answer = job.result()
        if not answer.granted or not answer.lease_id:
            raise RuntimeError(f'simulation operator claim failed: {answer.reason}')
        self.lease, self.renew_at = answer.lease_id, time.monotonic()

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


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '187'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or not os.environ.get('GZ_PARTITION', '').startswith('agv_minimal_nav_')):
        raise SystemExit('refusing to run outside isolated Gazebo acceptance')
    case, target = sys.argv[1:]
    if case not in {'drop', 'tf-skew'}:
        raise SystemExit(f'unknown sensor case: {case}')
    rclpy.init(args=[])
    with Path(target).open('w', encoding='utf-8') as log:
        node = SensorFaultAcceptance(log, case)
        try:
            node.run()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
