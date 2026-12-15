#!/usr/bin/env python3
"""Record a local ROS sensor/freshness window without controlling the robot."""

from __future__ import annotations

import argparse
import importlib.metadata
import json
import math
import os
import platform
import re
import stat
import sys
import time
from collections import defaultdict
from pathlib import Path


REPOSITORY = Path(__file__).resolve().parents[2]
WINDOW_TOPICS = {
    '/scan_raw': 'scan_raw',
    '/scan': 'scan',
    '/odom': 'odom',
    '/robot/drive_state': 'drive_state',
    '/robot/hardware_status': 'hardware_status',
    '/robot/usb_diagnostics': 'usb_diagnostics',
    '/robot/navigation/collision_sample': 'collision_sample',
    '/robot/navigation/lifecycle_readiness': 'lifecycle_readiness',
    '/cmd_vel_navigation': 'navigation_velocity',
}
HEADER_AGE_BOUNDS_MS = {
    'scan_raw': 1000.0,
    'scan': 1000.0,
    'odom': 450.0,
}
TF_POSE_MAX_AGE_MS = 150.0


def _pose_age_is_stale(age_ms: float) -> bool:
    """Reject non-finite and boundary-or-older monitor poses."""
    return not math.isfinite(age_ms) or age_ms >= TF_POSE_MAX_AGE_MS


def _percentile(values: list[float], percentile: float) -> float | None:
    """Return an order-statistic percentile for a non-empty sample list."""
    if not values:
        return None
    ordered = sorted(values)
    index = round((len(ordered) - 1) * percentile)
    return round(ordered[index], 3)


def _distribution(values: list[float]) -> dict[str, float | None]:
    """Summarize p50/p95/p99 and maximum values without third-party packages."""
    return {
        'p50': _percentile(values, 0.50),
        'p95': _percentile(values, 0.95),
        'p99': _percentile(values, 0.99),
        'max': round(max(values), 3) if values else None,
    }


def _summary_rates(times: dict[str, list[int]], duration_s: float) -> dict:
    """Calculate delivered topic rate and inter-arrival gaps."""
    rates = {}
    for topic, stamps in times.items():
        gaps = [
            (right - left) / 1_000_000.0
            for left, right in zip(stamps, stamps[1:])
            if right >= left
        ]
        rates[topic] = {
            'samples': len(stamps),
            'observed_hz': round(len(stamps) / duration_s, 3),
            'gap_first_ms': round(gaps[0], 3) if gaps else None,
            'gap_last_ms': round(gaps[-1], 3) if gaps else None,
            'gap_p50_p95_p99_max_ms': _distribution(gaps),
        }
    return rates


def _source_sha() -> str:
    """Read the release identity from Git or the extracted release directory."""
    import subprocess

    try:
        result = subprocess.run(
            ['git', '-C', str(REPOSITORY), 'rev-parse', 'HEAD'],
            check=True, capture_output=True, text=True, timeout=2,
        )
        return result.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        release_sha = os.environ.get('AGV_RELEASE_SHA', '')
        if re.fullmatch('[0-9a-f]{7,40}', release_sha):
            return release_sha
        match = re.fullmatch('agv-usb-([0-9a-f]{7,40})', REPOSITORY.name)
        if match:
            return match.group(1)
    return 'unknown'


def _open_private_output(path: Path):
    """Create a new mode-0600 regular file, refusing device paths and symlinks."""
    if str(path).startswith('/dev/'):
        raise ValueError('output must not point to a device path')
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    if hasattr(os, 'O_NOFOLLOW'):
        flags |= os.O_NOFOLLOW
    descriptor = os.open(path, flags, 0o600)
    if not stat.S_ISREG(os.fstat(descriptor).st_mode):
        os.close(descriptor)
        raise ValueError('output must be a newly created regular file')
    return os.fdopen(descriptor, 'w', encoding='utf-8')


def _parser() -> argparse.ArgumentParser:
    """Build a limited, observer-only CLI with fixed topic names."""
    parser = argparse.ArgumentParser(
        description=(
            'Observe local ROS topics and TF only. This tool has no USB, '
            'network-host, credential, ARM, or motion-control options.'
        ),
    )
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--discovery-timeout', type=float, default=60.0)
    parser.add_argument('--output', type=Path, default=Path('-'))
    return parser


def main(argv: list[str] | None = None) -> int:
    """Observe one complete post-discovery window and write sanitized JSONL."""
    args = _parser().parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds < 60.0:
        print('sensor window must be at least 60 seconds', file=sys.stderr)
        return 2
    if (not math.isfinite(args.discovery_timeout)
            or args.discovery_timeout <= 0.0):
        print('discovery timeout must be positive and finite', file=sys.stderr)
        return 2
    if _source_sha() == 'unknown':
        print(
            'release SHA unavailable; use a Git checkout or extracted agv-usb-SHA directory',
            file=sys.stderr,
        )
        return 2

    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.duration import Duration
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformException, TransformListener
        from vehicle_operator_interfaces.msg import CollisionSample
    except ImportError as error:
        print(
            f'ROS 2 observer dependencies unavailable: {error}',
            file=sys.stderr,
        )
        return 2

    class SensorWindow(Node):
        """Collect the fixed Full USB scan, odometry, health and TF window."""

        def __init__(self) -> None:
            super().__init__('usb_sensor_window')
            if bool(self.get_parameter('use_sim_time').value):
                raise ValueError('sensor window requires the local wall clock')
            self.started_ns: int | None = None
            self.deadline_ns: int | None = None
            self.discovery_deadline_ns = (
                time.monotonic_ns()
                + int(args.discovery_timeout * 1_000_000_000)
            )
            self.counts = defaultdict(int)
            self.publisher_counts = {}
            self.times: dict[str, list[int]] = defaultdict(list)
            self.header_ages: dict[str, list[float]] = defaultdict(list)
            self.events: list[dict] = []
            self.tf_counts = defaultdict(int)
            self.byte_count = 0
            self.stale_headers = 0
            self.collision_sequence_reorders = 0
            self.collision_sequence = 0
            self.collision_sequence_gaps = 0
            self.stop_epoch: int | None = None
            self.revoke_at_ns: int | None = None
            self.first_zero_after_revoke_ns: int | None = None
            self.nonzero_after_revoke = 0
            self.latest_drive: dict | None = None
            self.latest_hardware: dict | None = None
            self.latest_diagnostics: dict | None = None
            self.latest_lifecycle: dict | None = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
            self.subscriptions = [
                self.create_subscription(
                    LaserScan, '/scan_raw',
                    lambda message: self._scan('scan_raw', message),
                    qos_profile_sensor_data,
                ),
                self.create_subscription(
                    LaserScan, '/scan',
                    lambda message: self._scan('scan', message),
                    qos_profile_sensor_data,
                ),
                self.create_subscription(
                    Odometry, '/odom', self._odometry, qos_profile_sensor_data,
                ),
                self.create_subscription(
                    String, '/robot/drive_state', self._drive_state, 10,
                ),
                self.create_subscription(
                    String, '/robot/hardware_status', self._hardware, 10,
                ),
                self.create_subscription(
                    String, '/robot/usb_diagnostics', self._diagnostics, 10,
                ),
                self.create_subscription(
                    String, '/robot/navigation/lifecycle_readiness',
                    self._lifecycle, 10,
                ),
                self.create_subscription(
                    CollisionSample, '/robot/navigation/collision_sample',
                    self._collision, 10,
                ),
                self.create_subscription(
                    Twist, '/cmd_vel_navigation', self._navigation_velocity, 10,
                ),
            ]
            self.create_timer(0.1, self._tick)

        @staticmethod
        def _stamp_ns(message) -> int:
            return (
                int(message.header.stamp.sec) * 1_000_000_000
                + int(message.header.stamp.nanosec)
            )

        def _ready_publishers(self) -> dict[str, int]:
            return {
                label: len(self.get_publishers_info_by_topic(topic))
                for topic, label in WINDOW_TOPICS.items()
            }

        def _tick(self) -> None:
            now_ns = time.monotonic_ns()
            counts = self._ready_publishers()
            if self.started_ns is None:
                if all(counts.get(label) == 1 for label in WINDOW_TOPICS.values()):
                    self.started_ns = now_ns
                    self.deadline_ns = now_ns + int(args.seconds * 1_000_000_000)
                    self.publisher_counts = counts
                    self.events.append({
                        'type': 'discovery',
                        'monotonic_ns': now_ns,
                        'publisher_counts': counts,
                        'window_seconds': args.seconds,
                    })
                elif now_ns >= self.discovery_deadline_ns:
                    self.publisher_counts = counts
                    self.get_logger().error('required topic publishers were not discovered')
                    rclpy.shutdown()
                    return
            elif now_ns >= self.deadline_ns:
                rclpy.shutdown()

        def _record_header(self, topic: str, message, payload_bytes: int) -> None:
            if self.started_ns is None:
                return
            received_ns = time.monotonic_ns()
            stamp_ns = self._stamp_ns(message)
            now_ros_ns = self.get_clock().now().nanoseconds
            age_ms = (now_ros_ns - stamp_ns) / 1_000_000.0
            label = topic.lstrip('/')
            self.counts[label] += 1
            self.times[label].append(received_ns)
            self.header_ages[label].append(age_ms)
            self.byte_count += payload_bytes
            bound = HEADER_AGE_BOUNDS_MS[label]
            if age_ms < -100.0 or age_ms > bound:
                self.stale_headers += 1
            self.events.append({
                'type': 'sample',
                'topic': topic,
                'sample_index': self.counts[label],
                'source_stamp_ns': stamp_ns,
                'received_monotonic_ns': received_ns,
                'header_age_ms': round(age_ms, 3),
                'header_age_bound_ms': bound,
                'payload_bytes_estimate': payload_bytes,
            })

        def _scan(self, label: str, message: LaserScan) -> None:
            payload_bytes = (
                len(message.ranges) * 4 + len(message.intensities) * 4
            )
            self._record_header(f'/{label}', message, payload_bytes)
            if self.started_ns is None or label != 'scan':
                return
            stamp = Time.from_msg(message.header.stamp)
            checks = (
                ('odom_to_base', 'odom', 'base_footprint'),
                ('base_to_lidar', 'base_footprint', 'lidar_link'),
                ('map_to_base', 'map', 'base_footprint'),
            )
            tf_result = {}
            scan_stamp_ns = self._stamp_ns(message)
            for name, target, source in checks:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        target, source, stamp, timeout=Duration(seconds=0.0),
                    )
                    tf_stamp_ns = self._stamp_ns(transform)
                    tf_age_ms = (
                        self.get_clock().now().nanoseconds - tf_stamp_ns
                    ) / 1_000_000.0
                    pose_to_scan_ms = abs(scan_stamp_ns - tf_stamp_ns) / 1e6
                    tf_result[name] = {
                        'available_at_scan_time': True,
                        'transform_age_ms': round(tf_age_ms, 3),
                        'pose_to_scan_ms': round(pose_to_scan_ms, 3),
                    }
                    self.tf_counts[name] += 1
                    if (name == 'odom_to_base'
                            and _pose_age_is_stale(pose_to_scan_ms)):
                        self.tf_counts['odom_to_base_pose_stale'] += 1
                except TransformException:
                    tf_result[name] = {'available_at_scan_time': False}
                    self.tf_counts[f'{name}_missing'] += 1
            self.events.append({
                'type': 'tf_at_scan',
                'scan_sample_index': self.counts['scan'],
                'transforms': tf_result,
            })

        def _odometry(self, message: Odometry) -> None:
            self._record_header('/odom', message, 256)

        @staticmethod
        def _load_object(text: str) -> dict | None:
            try:
                value = json.loads(text)
            except (TypeError, ValueError, json.JSONDecodeError):
                return None
            return value if isinstance(value, dict) else None

        def _string_event(self, topic: str, message: String, payload: dict) -> None:
            if self.started_ns is None:
                return
            received_ns = time.monotonic_ns()
            label = WINDOW_TOPICS[topic]
            self.counts[label] += 1
            self.times[label].append(received_ns)
            self.byte_count += len(message.data.encode('utf-8'))
            self.events.append({
                'type': 'sample',
                'topic': topic,
                'sample_index': self.counts[label],
                'received_monotonic_ns': received_ns,
                **payload,
            })

        def _drive_state(self, message: String) -> None:
            value = self._load_object(message.data)
            if value is None:
                return
            fields = (
                'version', 'linked', 'armed', 'motion_enabled', 'auto_locked',
                'lease_age_ms', 'stop_reason', 'state_age_s', 'control_source',
                'ps4_active',
            )
            safe = {key: value[key] for key in fields if key in value}
            self.latest_drive = safe
            self._string_event('/robot/drive_state', message, {'status': safe})

        def _hardware(self, message: String) -> None:
            value = self._load_object(message.data)
            status = value.get('status') if isinstance(value, dict) else None
            if not isinstance(status, dict):
                return
            fields = ('state', 'fault', 'stop_reason', 'battery_v')
            control = status.get('control')
            safe = {key: status[key] for key in fields if key in status}
            for key in ('protocol', 'firmware'):
                if isinstance(status.get(key), str):
                    safe[key] = _safe_version(status[key])
            if isinstance(control, dict):
                safe['control'] = {
                    key: control[key]
                    for key in (
                        'snapshot_stale', 'deadline_ok', 'armed',
                        'motion_enabled', 'auto_locked', 'ps4_active',
                    )
                    if key in control
                }
            self.latest_hardware = safe
            self._string_event(
                '/robot/hardware_status', message,
                {'age_s': value.get('age_s'), 'status': safe},
            )

        def _diagnostics(self, message: String) -> None:
            value = self._load_object(message.data)
            if value is None:
                return
            allowed = (
                'connected', 'ready', 'dropped_records', 'rejected_records',
                'stale_records', 'outer_sequence_gaps',
                'outer_sequence_reorders', 'event_queue_depth',
                'drive_queue_depth', 'outbound_queue_depth', 'reconnect_count',
                'scan_age_s', 'hardware_age_s', 'scan_published',
                'scan_rejections', 'scan_sequence_gaps', 'scan_sequence_reorders',
                'reassembly_rejections',
                'hardware_rejections',
            )
            safe = {key: value[key] for key in allowed if key in value}
            self.latest_diagnostics = safe
            self._string_event('/robot/usb_diagnostics', message, {'diagnostics': safe})

        def _lifecycle(self, message: String) -> None:
            value = self._load_object(message.data)
            if value is None:
                return
            nodes = value.get('nodes')
            safe_nodes = {}
            if isinstance(nodes, dict):
                safe_nodes = {
                    name: bool(item.get('active'))
                    for name, item in nodes.items()
                    if isinstance(name, str) and isinstance(item, dict)
                }
            safe = {
                'nodes_active': safe_nodes,
                'execution_ready': value.get('execution_ready') is True,
                'motion_ready': value.get('motion_ready') is True,
                'blocker_present': bool(value.get('start_blocker')),
            }
            self.latest_lifecycle = safe
            self._string_event(
                '/robot/navigation/lifecycle_readiness', message,
                {'lifecycle': safe},
            )

        def _collision(self, message: CollisionSample) -> None:
            if self.started_ns is None:
                return
            received_ns = time.monotonic_ns()
            self.counts['collision_sample'] += 1
            self.times['collision_sample'].append(received_ns)
            self.byte_count += len(message.instance.encode('utf-8')) + 25
            sequence = int(message.sequence)
            if self.collision_sequence:
                if sequence <= self.collision_sequence:
                    self.collision_sequence_reorders += 1
                elif sequence > self.collision_sequence + 1:
                    self.collision_sequence_gaps += (
                        sequence - self.collision_sequence - 1
                    )
            self.collision_sequence = sequence
            if self.stop_epoch is None:
                self.stop_epoch = int(message.stop_epoch)
            elif message.stop_epoch > self.stop_epoch:
                self.stop_epoch = int(message.stop_epoch)
                self.revoke_at_ns = received_ns
                self.first_zero_after_revoke_ns = None
            self.events.append({
                'type': 'collision_sample',
                'received_monotonic_ns': received_ns,
                'sequence': int(message.sequence),
                'stop_epoch': int(message.stop_epoch),
                'clear': bool(message.clear),
                'steady_age_ms': round(
                    (time.monotonic_ns() - int(message.steady_ns)) / 1_000_000.0,
                    3,
                ),
            })

        @staticmethod
        def _nonzero(message: Twist) -> bool:
            return any((
                message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z,
            ))

        def _navigation_velocity(self, message: Twist) -> None:
            if self.started_ns is None:
                return
            now_ns = time.monotonic_ns()
            self.counts['navigation_velocity'] += 1
            self.times['navigation_velocity'].append(now_ns)
            self.byte_count += 48
            nonzero = self._nonzero(message)
            if self.revoke_at_ns is not None and nonzero:
                self.nonzero_after_revoke += 1
            elif (self.revoke_at_ns is not None and not nonzero
                    and self.first_zero_after_revoke_ns is None):
                self.first_zero_after_revoke_ns = now_ns
            self.events.append({
                'type': 'velocity_after_revoke',
                'received_monotonic_ns': now_ns,
                'nonzero': nonzero,
                'after_revoke': self.revoke_at_ns is not None,
            })

        def make_summary(self, completed: bool) -> dict:
            duration = (
                max(0.0, (time.monotonic_ns() - self.started_ns) / 1e9)
                if self.started_ns is not None else 0.0
            )
            publishers = self.publisher_counts or self._ready_publishers()
            missing_publishers = sorted(
                label for label in WINDOW_TOPICS.values()
                if publishers.get(label) != 1
            )
            required_samples = (
                'scan_raw', 'scan', 'odom', 'drive_state', 'hardware_status',
                'usb_diagnostics', 'collision_sample', 'lifecycle_readiness',
                'navigation_velocity',
            )
            missing_samples = sorted(
                label for label in required_samples if self.counts[label] == 0
            )
            tf_failures = sum(
                count for name, count in self.tf_counts.items()
                if name.endswith('_missing') or name.endswith('_pose_stale')
            )
            age_summary = {
                name: {
                    'distribution_ms': _distribution(values),
                    'bound_ms': HEADER_AGE_BOUNDS_MS[name],
                }
                for name, values in self.header_ages.items()
            }
            stop_latency_ms = None
            if (self.revoke_at_ns is not None
                    and self.first_zero_after_revoke_ns is not None):
                stop_latency_ms = round(
                    (self.first_zero_after_revoke_ns - self.revoke_at_ns) / 1e6,
                    3,
                )
            passed = (
                completed and self.started_ns is not None
                and not missing_publishers and not missing_samples
                and self.stale_headers == 0 and tf_failures == 0
                and (self.revoke_at_ns is None or self.nonzero_after_revoke == 0)
                and not (
                    self.revoke_at_ns is not None
                    and self.first_zero_after_revoke_ns is None
                )
                and _source_sha() != 'unknown'
            )
            return {
                'type': 'summary',
                'pass': passed,
                'scope': 'local ROS observer; physical vehicle behavior remains owner-verified',
                'source_sha': _source_sha(),
                'target': 'android-or-local-linux-observer',
                'ros_distro': os.environ.get('ROS_DISTRO', 'unknown'),
                'rclpy_version': _rclpy_version(),
                'termux_api_version': _safe_version(
                    os.environ.get('TERMUX_VERSION', 'not-detected'),
                ),
                'architecture': platform.machine(),
                'duration_s': round(duration, 3),
                'publisher_counts': publishers,
                'sample_counts': dict(self.counts),
                'topic_rates': _summary_rates(self.times, duration) if duration else {},
                'rate_measurement': (
                    'DDS subscriber delivery rate; publisher count is from ROS graph discovery'
                ),
                'tf_pose_max_age_ms': TF_POSE_MAX_AGE_MS,
                'header_age_ms': age_summary,
                'stale_header_samples': self.stale_headers,
                'sequence_gaps': (
                    {
                        'usb_outer': (
                            self.latest_diagnostics.get('outer_sequence_gaps', 0)
                            if self.latest_diagnostics else None
                        ),
                        'scan': (
                            self.latest_diagnostics.get('scan_sequence_gaps', 0)
                            if self.latest_diagnostics else None
                        ),
                        'collision_sample': self.collision_sequence_gaps,
                    }
                ),
                'sequence_reorders': {
                    'usb_outer': (
                        self.latest_diagnostics.get('outer_sequence_reorders')
                        if self.latest_diagnostics else None
                    ),
                    'scan': (
                        self.latest_diagnostics.get('scan_sequence_reorders')
                        if self.latest_diagnostics else None
                    ),
                    'collision_sample': self.collision_sequence_reorders,
                },
                'bytes_per_second_estimate': (
                    round(self.byte_count / duration, 3) if duration else 0.0
                ),
                'drops_and_queue': self.latest_diagnostics or {},
                'lease': self.latest_drive or {},
                'hardware': self.latest_hardware or {},
                'firmware_build_id': (
                    self.latest_hardware.get('firmware', 'not-reported')
                    if self.latest_hardware else 'not-reported'
                ),
                'tf_at_scan_time': dict(self.tf_counts),
                'lifecycle': self.latest_lifecycle or {},
                'stop_latency_ms': stop_latency_ms,
                'stop_latency_source': 'local ROS timestamps; no physical stop is commanded',
                'nonzero_commands_after_revoke': (
                    self.nonzero_after_revoke
                    if self.revoke_at_ns is not None else None
                ),
                'revoke_observed': self.revoke_at_ns is not None,
                'missing_publishers': missing_publishers,
                'missing_samples': missing_samples,
                'child_process_exit_codes': {},
                'credentials_and_private_addresses': 'not collected',
            }

    node = None
    completed = False
    try:
        rclpy.init(args=None)
        node = SensorWindow()
        rclpy.spin(node)
        completed = node.started_ns is not None and (
            node.deadline_ns is not None
            and time.monotonic_ns() >= node.deadline_ns
        )
        summary = node.make_summary(completed)
        for event in node.events:
            _write_row(args.output, event)
        _write_row(args.output, summary)
        return 0 if summary['pass'] else 1
    except KeyboardInterrupt:
        if node is not None:
            summary = node.make_summary(False)
            _write_row(args.output, summary)
        return 2
    except (OSError, RuntimeError, ValueError) as error:
        print(f"sensor window failed: {type(error).__name__}", file=sys.stderr)
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _close_output()


_file_stream = None


def _write_row(output: Path, row: dict) -> None:
    """Write sanitized JSONL to stdout or one new private regular file."""
    global _file_stream
    encoded = json.dumps(row, sort_keys=True, allow_nan=False)
    if str(output) == '-':
        print(encoded)
        return
    if _file_stream is None:
        _file_stream = _open_private_output(output)
    _file_stream.write(encoded + '\n')
    _file_stream.flush()


def _close_output() -> None:
    """Flush and release the private evidence file after one observer run."""
    global _file_stream
    if _file_stream is not None:
        _file_stream.close()
        _file_stream = None


def _safe_version(value: str) -> str:
    """Retain only a short version-like value from environment metadata."""
    if not isinstance(value, str):
        return 'not-detected'
    match = re.fullmatch(r'[A-Za-z0-9._+-]{1,64}', value)
    return match.group(0) if match else 'not-detected'


def _rclpy_version() -> str:
    """Read the installed Python ROS client version without host data."""
    try:
        return importlib.metadata.version('rclpy')
    except importlib.metadata.PackageNotFoundError:
        return 'unknown'


if __name__ == '__main__':
    raise SystemExit(main())
