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

"""Pure validation for admitting and supervising real-robot Nav2 goals."""

from __future__ import annotations

import math
from numbers import Real
from typing import Iterable, Mapping


DRIVE_MAX_AGE_SECONDS = 1.0
HARDWARE_MAX_AGE_SECONDS = 1.5
SCAN_MAX_AGE_SECONDS = 1.5
ODOMETRY_MAX_AGE_SECONDS = 0.45
NAV2_LIFECYCLE_MAX_AGE_SECONDS = 1.0
STAMP_FUTURE_TOLERANCE_SECONDS = 0.1

DRIVE_STATE_FIELDS = {
    'version', 'linked', 'armed', 'motion_enabled', 'auto_locked', 'lease_age_ms', 'stop_reason',
    'rtt_ms_p95', 'loss', 'state_age_s', 'boot_id', 'control_source',
    'ps4_receiver_ready', 'ps4_connected', 'ps4_active',
}

# These are lifecycle nodes configured by this repository's Nav2 bringup.
# A goal is admitted only when every server on the robot's active stack responds.
SINGLE_GOAL_NODES = (
    'controller_server', 'planner_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
)
NAV2_LIFECYCLE_NODES = frozenset({
    'controller_server', 'smoother_server', 'planner_server', 'route_server',
    'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
    'waypoint_follower', 'docking_server',
})

# Instantaneous ROS floor. Firmware independently blocks Auto below 7.2 V
# after its two-second hold. Always honor its stop even above this floor.
AUTONOMOUS_MIN_BATTERY_V = 6.5


def _finite(value: object) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, Real)
        and math.isfinite(float(value))
    )


def _fresh(received_at: object, now: object, maximum_age: float) -> bool:
    if not _finite(received_at) or not _finite(now):
        return False
    age = float(now) - float(received_at)
    return 0.0 <= age <= maximum_age


def _report_fresh(
    received_at: object, reported_age: object, now: object, maximum_age: float,
) -> bool:
    if not _fresh(received_at, now, maximum_age) or not _finite(reported_age):
        return False
    return 0.0 <= reported_age + float(now) - float(received_at) <= maximum_age


def fresh_message_stamp(stamp_seconds: object, now_seconds: object, maximum_age: float) -> bool:
    """Check sensor acquisition time independently of local callback receipt."""
    if not _finite(stamp_seconds) or not _finite(now_seconds):
        return False
    age = float(now_seconds) - float(stamp_seconds)
    return -STAMP_FUTURE_TOLERANCE_SECONDS <= age <= maximum_age


def usable_scan(
    ranges: Iterable[Real],
    angle_min: Real,
    angle_max: Real,
    angle_increment: Real,
    range_min: Real,
    range_max: Real,
) -> bool:
    """Return true for a well-formed scan with a return or +inf no-return."""
    metadata = (angle_min, angle_max, angle_increment, range_min, range_max)
    if not all(_finite(value) for value in metadata):
        return False
    if (angle_min > angle_max or angle_increment == 0.0 or range_min < 0.0
            or range_max <= 0.0 or range_min > range_max):
        return False
    try:
        return any(
            (_finite(value) and range_min <= value <= range_max)
            or (isinstance(value, Real) and not isinstance(value, bool)
                and math.isinf(float(value)) and value > 0.0)
            for value in ranges
        )
    except (TypeError, ValueError, OverflowError):
        return False


def usable_map(message: object) -> bool:
    """Validate occupancy-grid dimensions, origin, cells, and free space."""
    try:
        info = message.info
        width, height = info.width, info.height
        resolution = info.resolution
        origin = info.origin
        position = origin.position
        orientation = origin.orientation
        data = message.data
        q = (orientation.x, orientation.y, orientation.z, orientation.w)
        xyz = (position.x, position.y, position.z)
        if (type(width) is not int or type(height) is not int or width <= 0 or height <= 0
                or width * height != len(data) or not _finite(resolution)
                or resolution <= 0.0 or not all(_finite(v) for v in xyz + q)):
            return False
        if sum(float(value) ** 2 for value in q) <= 1e-12:
            return False
        values = list(data)
        if any(type(value) is not int or value < -1 or value > 100 for value in values):
            return False
        return any(0 <= value < 50 for value in values)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False


def usable_odometry(message: object) -> bool:
    """Validate finite planar pose/twist and the drive bridge's frame IDs."""
    try:
        if (message.header.frame_id != 'odom'
                or message.child_frame_id != 'base_footprint'):
            return False
        pose = message.pose.pose
        twist = message.twist.twist
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z,
            pose.orientation.w, twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        )
        if not all(_finite(value) for value in values):
            return False
        q = pose.orientation
        return q.x**2 + q.y**2 + q.z**2 + q.w**2 > 1e-12
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False


def usable_drive_status(sample: object) -> bool:
    return (valid_linked_drive_sample(sample) and sample['armed']
            and sample['control_source'] == 'rviz')


def valid_linked_drive_sample(sample: object) -> bool:
    if not isinstance(sample, Mapping) or sample.keys() != DRIVE_STATE_FIELDS:
        return False
    if (
        type(sample.get('version')) is not int
        or sample['version'] != 3
        or type(sample.get('linked')) is not bool
        or not sample['linked']
        or type(sample.get('armed')) is not bool
        or type(sample.get('motion_enabled')) is not bool
        or type(sample.get('auto_locked')) is not bool
        or sample.get('control_source') not in ('rviz', 'ps4')
        or not isinstance(sample.get('stop_reason'), str)
    ):
        return False
    for name in ('ps4_receiver_ready', 'ps4_connected', 'ps4_active'):
        if sample.get(name) is not None and type(sample[name]) is not bool:
            return False
    for name in ('boot_id', 'lease_age_ms'):
        value = sample.get(name)
        if value is not None and (type(value) is not int or not 0 <= value <= 0xffffffff):
            return False
    loss = sample.get('loss')
    if not _finite(loss) or not 0.0 <= loss <= 1.0:
        return False
    for name in ('state_age_s', 'rtt_ms_p95'):
        value = sample.get(name)
        if value is not None and (not _finite(value) or value < 0.0):
            return False
    state_age = sample.get('state_age_s')
    return state_age is not None and state_age <= DRIVE_MAX_AGE_SECONDS


def _hardware_usable(status: object, reported_age_s: object) -> bool:
    if not isinstance(status, Mapping) or not _finite(reported_age_s):
        return False
    if not 0.0 <= reported_age_s <= HARDWARE_MAX_AGE_SECONDS:
        return False
    control = status.get('control')
    calibration = status.get('calibration')
    hardware = status.get('hardware')
    battery = status.get('battery_v')
    if not isinstance(control, Mapping) or not isinstance(calibration, Mapping):
        return False
    if not isinstance(hardware, Mapping):
        return False
    return (
        status.get('state') in {'ready', 'driving'}
        and control.get('snapshot_stale') is False
        and calibration.get('drive_ready') is True
        and calibration.get('odometry_ready') is True
        and hardware.get('motor_driver') is True
        and hardware.get('motor_driver_io_ok') is True
        and hardware.get('imu') is True
        and hardware.get('heartbeat') is True
        and hardware.get('loop_task_watchdog') is True
        and _finite(battery)
    )


def _hardware_safety_clear(status: Mapping, *, pre_start: bool) -> bool:
    battery = status.get('battery_v')
    # HTTP exposes the firmware enum as "none/driving"; older callers use "none".
    return (
        status.get('fault') == 'none'
        and (
            status.get('stop_reason') in ('none', 'none/driving')
            # Firmware has no active command source between RViz takeover and Arm.
            or (pre_start and status.get('state') == 'ready'
                and status.get('stop_reason') == 'command-source-disconnected')
        )
        and _finite(battery)
        and battery >= AUTONOMOUS_MIN_BATTERY_V
    )


def navigation_readiness_missing(
    *,
    now: float,
    drive: object,
    drive_at: float,
    hardware_status: object,
    hardware_at: float,
    hardware_age_s: float,
    scan_valid: bool,
    scan_at: float,
    scan_age_s: float,
    odometry_valid: bool,
    odometry_at: float,
    odometry_age_s: float,
    map_valid: bool,
    localizer_active: bool,
    transforms_ready: bool,
    nav2_active: bool,
    action_ready: bool,
    require_auto_locked: bool,
    pre_start: bool = False,
) -> tuple[str, ...]:
    """Return every currently missing prerequisite for one navigation goal."""
    missing: list[str] = []
    drive_fresh = (
        _fresh(drive_at, now, DRIVE_MAX_AGE_SECONDS)
        and isinstance(drive, Mapping)
        and _finite(drive.get('state_age_s'))
        and 0.0 <= drive['state_age_s'] + now - drive_at <= DRIVE_MAX_AGE_SECONDS
    )
    # Start performs Arm itself. Only a stopped RViz handoff can precede Arm.
    before_arm = (
        pre_start and not require_auto_locked and drive_fresh
        and valid_linked_drive_sample(drive) and drive['control_source'] == 'rviz'
        and not drive['armed'] and not drive['motion_enabled'] and not drive['auto_locked']
        and drive['ps4_active'] is False
        and drive['stop_reason'] in ('none', 'not_armed', 'control_source_changed', 'operator_stop')
    )
    if not before_arm and (not drive_fresh or not usable_drive_status(drive)):
        if drive_fresh and isinstance(drive, Mapping) and drive.get('control_source') == 'ps4':
            missing.append('RViz control source is not selected')
        else:
            missing.append('fresh armed drive link')
    elif require_auto_locked and drive['auto_locked'] is not True:
        missing.append('Auto lock is not active')
    if not before_arm and isinstance(drive, Mapping) and drive.get('stop_reason') != 'none':
        missing.append('drive safety stop')
    if (not _fresh(hardware_at, now, HARDWARE_MAX_AGE_SECONDS)
            or not _hardware_usable(
                hardware_status,
                hardware_age_s + max(0.0, now - hardware_at),
            )):
        missing.append('fresh hardware status')
    elif not _hardware_safety_clear(hardware_status, pre_start=pre_start and not require_auto_locked):
        missing.append(
            'hardware interlock or low battery: '
            f"battery_v={hardware_status.get('battery_v')!r} "
            f'min_battery_v={AUTONOMOUS_MIN_BATTERY_V} '
            f"fault={hardware_status.get('fault')!r} "
            f"hardware_stop_reason={hardware_status.get('stop_reason')!r}"
        )
    if not scan_valid or not _report_fresh(
        scan_at, scan_age_s, now, SCAN_MAX_AGE_SECONDS,
    ):
        missing.append('fresh usable LiDAR scan')
    if not odometry_valid or not _report_fresh(
        odometry_at, odometry_age_s, now, ODOMETRY_MAX_AGE_SECONDS,
    ):
        missing.append('fresh valid odometry')
    if not map_valid:
        missing.append('usable occupancy map')
    if not localizer_active or not transforms_ready:
        missing.append('active localization and TF')
    if not nav2_active:
        missing.append('all required Nav2 lifecycle nodes active')
    if not action_ready:
        missing.append('Nav2 goal action available')
    return tuple(missing)
