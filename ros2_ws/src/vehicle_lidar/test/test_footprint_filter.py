import math
from pathlib import Path

import pytest

from vehicle_lidar.footprint_filter import (
    footprint_parameters,
    mask_footprint,
    measured_scan_time,
)

STEP = math.radians(1.0)
BOX = {"lidar_x": 0.19, "lidar_y": 0.0, "lidar_yaw": 0.0,
       "half_length": 0.293, "half_width": 0.181}


def test_rear_bar_returns_become_nan():
    ranges = [5.0] * 360
    ranges[135] = ranges[225] = 0.11  # rear-left / rear-right bars
    output = mask_footprint(ranges, 0.0, STEP, **BOX)
    assert math.isnan(output[135]) and math.isnan(output[225])
    assert output[0] == 5.0 and output[180] == 5.0


def test_obstacle_beyond_footprint_at_same_angle_is_kept():
    # At 135 deg the box edge is ~0.256 m away (|y| limit); 0.30 m is outside.
    ranges = [0.30 if i == 135 else 5.0 for i in range(360)]
    assert mask_footprint(ranges, 0.0, STEP, **BOX)[135] == 0.30


def test_front_obstacle_outside_box_kept_and_inside_masked():
    ranges = [5.0] * 360
    ranges[0] = 0.12  # x = 0.31 > 0.293
    ranges[1] = 0.08  # x = 0.27 inside
    output = mask_footprint(ranges, 0.0, STEP, **BOX)
    assert output[0] == 0.12 and math.isnan(output[1])


def test_front_back_mirror_mask_uses_published_ray_direction():
    ranges = [5.0] * 360
    ranges[0] = ranges[180] = 0.30
    output = mask_footprint(ranges, 0.0, STEP, **BOX, mirror_scan=True)
    assert output[0] == pytest.approx(0.30)  # published 0 deg: x = 0.49 m, outside
    assert math.isnan(output[180])  # published 180 deg: x = -0.11 m, self return


def test_left_right_mirror_moves_the_mask_to_the_opposite_side():
    box = dict(BOX, lidar_y=0.10)
    ranges = [5.0] * 360
    ranges[90] = ranges[270] = 0.20
    output = mask_footprint(ranges, 0.0, STEP, **box, mirror_scan_left_right=True)
    assert output[90] == pytest.approx(0.20)  # published left ray is outside
    assert math.isnan(output[270])  # published right ray returns inside the footprint


def test_non_finite_values_pass_through_unchanged():
    output = mask_footprint([math.inf, math.nan, -math.inf], 0.0, STEP, **BOX)
    assert output[0] == math.inf and math.isnan(output[1]) and output[2] == -math.inf


def test_yaw_rotates_rays_into_base_link():
    # A 0.15 m return dead ahead of a lidar yawed 90 deg lies at base (0.19, 0.15).
    box = dict(BOX, lidar_yaw=math.pi / 2)
    assert math.isnan(mask_footprint([0.15], 0.0, STEP, **box)[0])
    assert mask_footprint([0.15], 0.0, STEP, **BOX)[0] == 0.15


def test_measured_scan_time_uses_positive_sensor_stamp_delta():
    """Use the actual nanosecond stamp interval as the scan period."""
    period = measured_scan_time(1_200_000_000, 1_000_000_000)
    assert period == pytest.approx(0.2)


@pytest.mark.parametrize(('current_ns', 'previous_ns'), [
    (1_000_000_000, None),
    (1_000_000_000, 1_000_000_000),
    (999_000_000, 1_000_000_000),
])
def test_scan_period_rejects_invalid_deltas(current_ns, previous_ns):
    """Wait for two strictly increasing source timestamps before publishing."""
    assert measured_scan_time(current_ns, previous_ns) is None


@pytest.mark.parametrize("profile,lidar_x,lidar_yaw", [
    ("robot_params.yaml", 0.19, 0.0),
    ("robot_params_real.yaml", 0.200, 0.06),
])
def test_parameters_come_from_robot_profiles(profile, lidar_x, lidar_yaw):
    root = Path(__file__).resolve().parents[4]
    params = footprint_parameters(str(root / "config" / "robot" / profile))
    assert params["lidar_x"] == pytest.approx(lidar_x)
    assert params["lidar_yaw"] == pytest.approx(lidar_yaw)
    assert params["half_length"] == pytest.approx(0.273 + 0.02)
    assert params["half_width"] == pytest.approx(0.161 + 0.02)


def test_mirrored_scan_mask_uses_published_ray_direction():
    ranges = [5.0] * 360
    ranges[0] = 0.30
    ranges[180] = 0.12
    published = mask_footprint(ranges, 0.0, STEP, **BOX)
    compatible = mask_footprint(ranges, 0.0, STEP, **BOX, mirror_scan=True)
    assert compatible == published
    assert published[0] == pytest.approx(0.30)
    assert math.isnan(published[180])
