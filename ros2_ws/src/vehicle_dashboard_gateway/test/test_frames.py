from __future__ import annotations

import math
from threading import Lock
import time
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.frames import apply_ros_transform_2d
from vehicle_dashboard_gateway.frames import occupancy_grid_payload
from vehicle_dashboard_gateway.frames import transform_point_2d, transform_to_pose_2d


def _transform(x, y, yaw):
    return SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y),
            rotation=SimpleNamespace(
                x=0.0,
                y=0.0,
                z=math.sin(yaw / 2.0),
                w=math.cos(yaw / 2.0),
            ),
        )
    )


def test_map_to_base_transform_produces_map_pose():
    pose = transform_to_pose_2d(_transform(2.5, -1.25, math.pi / 2.0))
    assert pose['x'] == 2.5
    assert pose['y'] == -1.25
    assert pose['yaw'] == pytest.approx(math.pi / 2.0)


def test_scan_points_are_rotated_and_translated_into_map_frame():
    transform = _transform(2.0, 3.0, math.pi / 2.0)
    point = transform_point_2d(1, 0, 2, 3, 0, 0, math.sqrt(0.5), math.sqrt(0.5))
    assert point == pytest.approx((2, 4))
    points = apply_ros_transform_2d(((1.0, 0.0), (0.0, 2.0)), transform)
    assert points[0] == pytest.approx({'x': 2.0, 'y': 4.0})
    assert points[1] == pytest.approx({'x': 0.0, 'y': 3.0})


def test_occupancy_payload_keeps_cells_and_origin_yaw():
    transform = _transform(-4.0, 2.0, -math.pi / 4.0)
    message = SimpleNamespace(
        info=SimpleNamespace(
            width=2,
            height=2,
            resolution=0.05,
            origin=SimpleNamespace(
                position=transform.transform.translation,
                orientation=transform.transform.rotation,
            ),
        ),
        data=(-1, 0, 50, 100),
    )
    payload = occupancy_grid_payload(message)
    assert payload['data'] == [-1, 0, 50, 100]
    assert payload['origin'] == pytest.approx({
        'x': -4.0,
        'y': 2.0,
        'yaw': -math.pi / 4.0,
    })


def test_occupancy_payload_rejects_incomplete_or_invalid_map():
    transform = _transform(0.0, 0.0, 0.0)
    origin = SimpleNamespace(
        position=transform.transform.translation,
        orientation=transform.transform.rotation,
    )
    message = SimpleNamespace(
        info=SimpleNamespace(width=2, height=2, resolution=0.05, origin=origin),
        data=(0, 1, 2),
    )
    with pytest.raises(ValueError, match='length'):
        occupancy_grid_payload(message)


def test_gateway_discards_stale_lidar_timestamp_and_clears_old_map_points():
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=10_000_000_000),
    )
    node = SimpleNamespace(
        _lock=Lock(),
        _last_seen={'scan': 9.9},
        _lidar=[{'x': 1.0, 'y': 2.0}],
        get_clock=lambda: clock,
    )
    node._discard_scan = DashboardGateway._discard_scan.__get__(node)
    node._on_scan = DashboardGateway._on_scan.__get__(node)
    scan = SimpleNamespace(
        header=SimpleNamespace(
            frame_id='lidar_link',
            stamp=SimpleNamespace(sec=8, nanosec=0),
        ),
        scan_time=0.2,
        time_increment=0.0,
    )

    node._on_scan(scan)

    assert node._lidar == []
    assert 'scan' not in node._last_seen


def test_gateway_reports_lidar_rejection_reason_for_diagnostics():
    """Expose the reason invalid LiDAR input is rejected."""
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=10_000_000_000),
    )
    node = SimpleNamespace(
        _lock=Lock(),
        _last_seen={'scan': 9.9},
        _lidar=[{'x': 1.0, 'y': 2.0}],
        get_clock=lambda: clock,
    )
    node._discard_scan = DashboardGateway._discard_scan.__get__(node)
    node._on_scan = DashboardGateway._on_scan.__get__(node)
    scan = SimpleNamespace(
        header=SimpleNamespace(
            frame_id='mecanum_vehicle/lidar',
            stamp=SimpleNamespace(sec=10, nanosec=0),
        ),
        scan_time=0.2,
        time_increment=0.0,
    )

    node._on_scan(scan)

    assert node._lidar == []
    assert 'scan' not in node._last_seen
    assert node._last_scan_rejection == (
        "unexpected frame_id 'mecanum_vehicle/lidar'"
    )


def test_gateway_waits_for_exact_scan_transform_with_bounded_timeout():
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from builtin_interfaces.msg import Time as RosTime
    from vehicle_dashboard_gateway.gateway import DashboardGateway

    class TransformBuffer:
        def lookup_transform(self, target, source, stamp, timeout):
            assert target == 'map'
            assert source == 'lidar_link'
            assert stamp.nanoseconds == 8_200_000_000
            assert timeout.nanoseconds >= 1_000_000_000
            return _transform(1.0, 2.0, 0.0)

    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=8_300_000_000),
    )
    node = SimpleNamespace(
        _lock=Lock(),
        _last_seen={},
        _lidar=[],
        _last_scan_rejection='no valid LiDAR scan received',
        _scan_receipt=0,
        _scan_stamp_ns=None,
        _map_extend_pending=None,
        _max_lidar_points=1000,
        _tf_buffer=TransformBuffer(),
        get_clock=lambda: clock,
    )
    node._discard_scan = DashboardGateway._discard_scan.__get__(node)
    node._on_scan = DashboardGateway._on_scan.__get__(node)
    stamp = RosTime(sec=8, nanosec=200_000_000)
    scan = SimpleNamespace(
        header=SimpleNamespace(
            frame_id='lidar_link',
            stamp=stamp,
        ),
        scan_time=0.2,
        time_increment=0.0,
        angle_min=0.0,
        angle_increment=0.1,
        range_min=0.05,
        range_max=6.0,
        ranges=[1.0],
    )

    node._on_scan(scan)

    assert node._scan_receipt == 1
    assert node._scan_stamp_ns == 8_200_000_000
    assert node._lidar == [{'x': 2.0, 'y': 2.0}]
    assert 'scan' in node._last_seen
    assert node._last_scan_rejection is None


def test_gateway_does_not_refresh_manual_guard_from_a_delayed_scan():
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from builtin_interfaces.msg import Time as RosTime
    from vehicle_dashboard_gateway.gateway import DashboardGateway
    from vehicle_dashboard_gateway.manual_clearance import ManualClearanceGuard

    class TransformBuffer:
        def lookup_transform(self, target, source, stamp, timeout):
            assert source == 'lidar_link'
            if target == 'map':
                assert timeout.nanoseconds >= 1_000_000_000
            else:
                assert target == 'base_footprint'
                assert timeout.nanoseconds == 0
            return _transform(0.0, 0.0, 0.0)

    now_mono = time.monotonic()
    guard = ManualClearanceGuard(0.293, 0.181)
    assert guard.update_scan(((2.0, 0.0),), now_mono, transform_valid=True)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=now_mono,
    ) is None
    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=8_300_000_000),
    )
    node = SimpleNamespace(
        _lock=Lock(), _last_seen={}, _lidar=[], _manual_clearance=guard,
        _last_scan_rejection=None, _scan_receipt=0, _scan_stamp_ns=None,
        _map_extend_pending=None, _max_lidar_points=1000,
        _tf_buffer=TransformBuffer(), get_clock=lambda: clock,
    )
    node._discard_scan = DashboardGateway._discard_scan.__get__(node)
    node._on_scan = DashboardGateway._on_scan.__get__(node)
    scan = SimpleNamespace(
        header=SimpleNamespace(
            frame_id='lidar_link', stamp=RosTime(sec=7, nanosec=700_000_000),
        ),
        scan_time=0.2, time_increment=0.0, angle_min=0.0,
        angle_increment=0.1, range_min=0.05, range_max=6.0, ranges=[1.0],
    )

    node._on_scan(scan)

    state = guard.snapshot(time.monotonic())
    assert not state['ready']
    assert state['selected_m'] == pytest.approx(0.40)
    assert state['blocked']
    assert guard.take_command_reset_required()


def test_gateway_manual_clearance_uses_full_scan_when_map_points_are_downsampled():
    pytest.importorskip('rclpy')
    pytest.importorskip('slam_toolbox.srv')
    from builtin_interfaces.msg import Time as RosTime
    from vehicle_dashboard_gateway.gateway import DashboardGateway
    from vehicle_dashboard_gateway.manual_clearance import ManualClearanceGuard

    class TransformBuffer:
        def lookup_transform(self, target, source, stamp, timeout):
            assert source == 'lidar_link'
            if target == 'map':
                assert timeout.nanoseconds >= 1_000_000_000
                return _transform(1.0, 2.0, 0.0)
            assert target == 'base_footprint'
            assert timeout.nanoseconds == 0
            return _transform(0.19, 0.0, 0.0)

    guard = ManualClearanceGuard(0.293, 0.181)
    now_mono = time.monotonic()
    assert guard.update_scan(((2.0, 0.0),), now_mono, transform_valid=True)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=now_mono,
    ) is None
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=8_300_000_000))
    node = SimpleNamespace(
        _lock=Lock(), _last_seen={}, _lidar=[], _manual_clearance=guard,
        _last_scan_rejection=None, _scan_receipt=0, _scan_stamp_ns=None,
        _map_extend_pending=None, _max_lidar_points=1,
        _tf_buffer=TransformBuffer(), get_clock=lambda: clock,
    )
    node._discard_scan = DashboardGateway._discard_scan.__get__(node)
    node._on_scan = DashboardGateway._on_scan.__get__(node)
    scan = SimpleNamespace(
        header=SimpleNamespace(
            frame_id='lidar_link', stamp=RosTime(sec=8, nanosec=200_000_000),
        ),
        scan_time=0.2, time_increment=0.0, angle_min=0.0,
        angle_increment=0.01, range_min=0.05, range_max=6.0,
        ranges=[2.0, 0.45],
    )

    node._on_scan(scan)

    assert len(node._lidar) == 1  # Dashboard display obeys max_lidar_points.
    assert guard.apply((0.10, 0.0, 0.0), time.monotonic()) == (0.0, 0.0, 0.0)
