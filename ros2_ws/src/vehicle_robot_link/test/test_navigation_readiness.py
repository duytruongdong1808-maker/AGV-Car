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

"""Regression coverage for real-robot Nav2 admission and runtime gates."""

import math
from types import SimpleNamespace

import pytest

from vehicle_robot_link.navigation_readiness import (
    fresh_message_stamp,
    NAV2_LIFECYCLE_NODES,
    navigation_readiness_missing,
    usable_map,
    usable_odometry,
    usable_scan,
)


def _map(*, data=(0, 100), width=2, height=1, yaw=0.0):
    return SimpleNamespace(
        info=SimpleNamespace(
            width=width,
            height=height,
            resolution=0.05,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=1.0, y=-2.0, z=0.0),
                orientation=SimpleNamespace(
                    x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2),
                ),
            ),
        ),
        data=list(data),
    )


def _odom(frame='odom', child='base_footprint'):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        child_frame_id=child,
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        )),
    )


def _hardware(**overrides):
    return {
        'state': 'ready',
        'fault': 'none',
        'stop_reason': 'none',
        'control': {'snapshot_stale': False},
        'calibration': {'drive_ready': True, 'odometry_ready': True},
        'hardware': {
            'motor_driver': True,
            'motor_driver_io_ok': True,
            'imu': True,
            'heartbeat': True,
            'loop_task_watchdog': True,
        },
        'battery_v': 7.8,
        **overrides,
    }


def _drive(**overrides):
    return {
        'version': 3,
        'linked': True,
        'armed': True,
        'motion_enabled': True,
        'auto_locked': True,
        'lease_age_ms': 10,
        'stop_reason': 'none',
        'rtt_ms_p95': 20.0,
        'loss': 0.0,
        'state_age_s': 0.05,
        'boot_id': 4,
        'control_source': 'rviz',
        'ps4_receiver_ready': True,
        'ps4_connected': False,
        'ps4_active': False,
        **overrides,
    }


def _ready(**overrides):
    values = {
        'now': 100.0,
        'drive': _drive(),
        'drive_at': 100.0,
        'hardware_status': _hardware(),
        'hardware_at': 100.0,
        'hardware_age_s': 0.1,
        'scan_valid': True,
        'scan_at': 100.0,
        'scan_age_s': 0.05,
        'odometry_valid': True,
        'odometry_at': 100.0,
        'odometry_age_s': 0.05,
        'map_valid': True,
        'localizer_active': True,
        'transforms_ready': True,
        'nav2_active': True,
        'action_ready': True,
        'require_auto_locked': True,
    }
    values.update(overrides)
    return navigation_readiness_missing(**values)


@pytest.mark.parametrize('reason', ['none', 'control_source_changed', 'operator_stop'])
def test_pre_start_does_not_require_arm_or_auto_but_execution_does(reason):
    drive = _drive(armed=False, auto_locked=False, motion_enabled=False, stop_reason=reason)
    before = dict(drive=drive, pre_start=True, require_auto_locked=False)
    assert _ready(**before) == ()
    idle = _hardware(stop_reason='command-source-disconnected')
    assert _ready(**before, hardware_status=idle) == ()
    assert _ready(hardware_status=idle)
    assert _ready(**before, hardware_status=dict(idle, battery_v=0.))
    assert _ready(**before, hardware_status=dict(idle, fault='watchdog'))
    assert 'fresh armed drive link' in _ready(drive=drive)
    assert _ready(**before, odometry_age_s=1.) == ('fresh valid odometry',)
    assert _ready(**before, localizer_active=False) == ('active localization and TF',)
    assert _ready(**before, hardware_status=_hardware(battery_v=0.))
    drive['stop_reason'] = 'interlock'
    assert _ready(**before)


def test_complete_fresh_robot_stack_is_ready_for_dashboard_navigation():
    assert _ready() == ()


@pytest.mark.parametrize('stop_reason', ['none', 'none/driving'])
def test_http_hardware_status_accepts_exact_no_stop_values(stop_reason):
    assert _ready(hardware_status=_hardware(stop_reason=stop_reason)) == ()


@pytest.mark.parametrize('stop_reason', ['no-ps4-command', 'unknown', 'none/driving-now'])
def test_http_hardware_status_rejects_stops_and_unrecognized_values(stop_reason):
    assert _ready(hardware_status=_hardware(stop_reason=stop_reason)) == (
        'hardware interlock or low battery: battery_v=7.8 min_battery_v=6.5 '
        f"fault='none' hardware_stop_reason={stop_reason!r}",
    )


def test_voltage_dip_does_not_override_firmware_battery_stop():
    for volts in (6.5, 7.1):
        assert _ready(hardware_status=_hardware(battery_v=volts)) == ()
        assert 'drive safety stop' in _ready(
            hardware_status=_hardware(battery_v=volts), drive=_drive(stop_reason='battery_low'),
        )


def test_ps4_selected_blocks_navigation_readiness():
    assert _ready(drive=_drive(control_source='ps4')) == (
        'RViz control source is not selected',
    )


def test_return_home_keeps_manual_recovery_policy_without_auto_lock_bypass():
    assert _ready(
        drive=_drive(auto_locked=False), require_auto_locked=False,
    ) == ()
    assert _ready(drive=_drive(auto_locked=False)) == ('Auto lock is not active',)


@pytest.mark.parametrize('changes, expected', [
    ({'drive': None}, 'fresh armed drive link'),
    ({'drive_at': 98.9}, 'fresh armed drive link'),
    ({'now': 100.2, 'drive': _drive(state_age_s=0.9)}, 'fresh armed drive link'),
    ({'drive': _drive(linked=False)}, 'fresh armed drive link'),
    ({'drive': _drive(armed=False)}, 'fresh armed drive link'),
    ({'drive': _drive(stop_reason='proximity_stop')}, 'drive safety stop'),
    ({'hardware_at': 98.4}, 'fresh hardware status'),
    ({'hardware_age_s': 2.0}, 'fresh hardware status'),
    ({'now': 100.2, 'hardware_age_s': 1.4}, 'fresh hardware status'),
    ({'hardware_status': _hardware(fault='motor-driver')},
     'hardware interlock or low battery: battery_v=7.8 min_battery_v=6.5 '
     "fault='motor-driver' hardware_stop_reason='none'"),
    ({'hardware_status': _hardware(battery_v=6.49)},
     'hardware interlock or low battery: battery_v=6.49 min_battery_v=6.5 '
     "fault='none' hardware_stop_reason='none'"),
    ({'scan_at': 98.4}, 'fresh usable LiDAR scan'),
    ({'now': 100.2, 'scan_age_s': 1.4}, 'fresh usable LiDAR scan'),
    ({'odometry_at': 99.5}, 'fresh valid odometry'),
    ({'now': 100.1, 'odometry_age_s': 0.4}, 'fresh valid odometry'),
    ({'map_valid': False}, 'usable occupancy map'),
    ({'localizer_active': False}, 'active localization and TF'),
    ({'transforms_ready': False}, 'active localization and TF'),
    ({'nav2_active': False}, 'all required Nav2 lifecycle nodes active'),
    ({'action_ready': False}, 'Nav2 goal action available'),
])
def test_each_required_readiness_input_fails_closed(changes, expected):
    assert expected in _ready(**changes)


def test_scan_validator_accepts_valid_returns_and_no_return_ranges():
    assert usable_scan([1.2, float('inf'), float('nan')], -1.0, 1.0, 0.1, 0.1, 10.0)
    assert not usable_scan([float('nan'), float('nan')], -1.0, 1.0, 0.1, 0.1, 10.0)
    assert not usable_scan([0.05, 10.1], -1.0, 1.0, 0.1, 0.1, 10.0)


def test_map_validator_handles_rotated_origins_and_rejects_invalid_grids():
    assert usable_map(_map(yaw=0.7))
    assert not usable_map(_map(data=(-1, 100)))
    assert not usable_map(_map(width=0))
    assert not usable_map(_map(data=(0,), width=2))


def test_odometry_validator_requires_finite_values_and_expected_frames():
    assert usable_odometry(_odom())
    assert not usable_odometry(_odom(frame='map'))
    invalid = _odom()
    invalid.twist.twist.linear.x = float('nan')
    assert not usable_odometry(invalid)


def test_sensor_acquisition_stamps_reject_stale_and_far_future_messages():
    assert fresh_message_stamp(99.75, 100.0, 0.45)
    assert not fresh_message_stamp(99.5, 100.0, 0.45)
    assert fresh_message_stamp(100.05, 100.0, 0.45)
    assert not fresh_message_stamp(100.2, 100.0, 0.45)


def test_nav2_gate_covers_lifecycle_nodes_without_extra_command_authority():
    assert {
        'controller_server', 'smoother_server', 'planner_server', 'route_server',
        'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator',
        'waypoint_follower', 'docking_server',
    } <= NAV2_LIFECYCLE_NODES
