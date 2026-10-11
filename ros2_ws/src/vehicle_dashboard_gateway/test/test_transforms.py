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

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from vehicle_dashboard_gateway.transforms import (  # noqa: E402
    DEFAULT_TELEOP_LIMITS,
    MapGeometry,
    TeleopLimits,
    clamp,
    clamp_teleop,
    downsample_points,
    grid_cell_to_world,
    laser_scan_to_points,
    try_laser_scan_to_points,
    pixel_to_world,
    quaternion_to_yaw,
    world_to_grid_cell,
    world_to_pixel,
)


def test_quaternion_to_yaw_normalizes_and_wraps() -> None:
    scale = 3.0
    quarter_turn = math.sqrt(0.5) * scale
    assert quaternion_to_yaw(0.0, 0.0, quarter_turn, quarter_turn) == pytest.approx(
        math.pi / 2.0
    )
    assert quaternion_to_yaw(0.0, 0.0, -quarter_turn, quarter_turn) == pytest.approx(
        -math.pi / 2.0
    )


@pytest.mark.parametrize(
    "quaternion",
    [
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, math.nan),
        (0.0, 0.0, math.inf, 1.0),
    ],
)
def test_quaternion_to_yaw_rejects_invalid_quaternions(quaternion) -> None:
    with pytest.raises((TypeError, ValueError)):
        quaternion_to_yaw(*quaternion)


@pytest.fixture()
def geometry() -> MapGeometry:
    return MapGeometry(
        width=4,
        height=3,
        resolution=0.5,
        origin_x=-1.0,
        origin_y=2.0,
    )


def test_world_grid_and_pixel_conversion_uses_ros_origin_and_top_left_pixels(
    geometry: MapGeometry,
) -> None:
    assert world_to_grid_cell(-1.0, 2.0, geometry) == (0, 0)
    assert world_to_grid_cell(-0.51, 2.99, geometry) == (0, 1)
    assert world_to_pixel(-1.0, 2.0, geometry) == (0, 2)
    assert world_to_pixel(-1.0, 2.0, geometry, clip_to_bounds=True) == (0, 2)
    assert world_to_pixel(2.0, 2.0, geometry) is None
    assert world_to_pixel(2.0, 2.0, geometry, clip_to_bounds=True) == (3, 2)


def test_rotated_map_round_trips_cell_center() -> None:
    geometry = MapGeometry(
        width=10,
        height=10,
        resolution=0.2,
        origin_x=4.0,
        origin_y=-2.0,
        origin_yaw=math.pi / 2.0,
    )
    world = grid_cell_to_world(2, 1, geometry)
    assert world_to_grid_cell(*world, geometry) == (2, 1)
    pixel = world_to_pixel(*world, geometry)
    assert pixel == (2, 8)
    assert pixel_to_world(*pixel, geometry) == pytest.approx(world)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"width": 0, "height": 1, "resolution": 1.0, "origin_x": 0.0, "origin_y": 0.0},
        {"width": 1, "height": 1, "resolution": 0.0, "origin_x": 0.0, "origin_y": 0.0},
        {
            "width": 1,
            "height": 1,
            "resolution": math.nan,
            "origin_x": 0.0,
            "origin_y": 0.0,
        },
    ],
)
def test_map_geometry_rejects_invalid_dimensions_or_resolution(kwargs) -> None:
    with pytest.raises((TypeError, ValueError)):
        MapGeometry(**kwargs)


def test_laser_scan_skips_nonfinite_and_out_of_range_samples() -> None:
    points = laser_scan_to_points(
        [1.0, math.nan, math.inf, 1.0, 2.0],
        angle_min=0.0,
        angle_increment=math.pi / 2.0,
        range_min=0.2,
        range_max=1.5,
    )
    assert len(points) == 2
    assert points[0] == pytest.approx((1.0, 0.0))
    assert points[1] == pytest.approx((0.0, -1.0))


def test_laser_scan_downsampling_is_even_and_preserves_scan_order() -> None:
    points = laser_scan_to_points(
        [1.0] * 10,
        angle_min=0.0,
        angle_increment=0.1,
        max_points=4,
    )
    expected_indices = (0, 2, 5, 7)
    assert [math.atan2(y, x) for x, y in points] == pytest.approx(
        [index * 0.1 for index in expected_indices]
    )
    assert downsample_points([(0.0, 0.0), (1.0, 1.0)], 4) == (
        (0.0, 0.0),
        (1.0, 1.0),
    )


@pytest.mark.parametrize(
    "ranges, kwargs",
    [
        ([1.0], {"range_min": -0.1}),
        ([1.0], {"range_min": 2.0, "range_max": 1.0}),
        ([1.0], {"max_points": 0}),
    ],
)
def test_scan_rejects_invalid_limits(ranges, kwargs) -> None:
    with pytest.raises((TypeError, ValueError)):
        laser_scan_to_points(ranges, 0.0, 0.1, **kwargs)


def test_callback_scan_conversion_drops_invalid_metadata() -> None:
    assert try_laser_scan_to_points(
        [1.0],
        angle_min=math.nan,
        angle_increment=0.1,
        range_min=0.1,
        range_max=5.0,
    ) is None


def test_clamp_and_teleop_limits_cover_edges_and_reject_nonfinite() -> None:
    assert clamp(-2.0, -1.0, 1.0) == -1.0
    assert clamp(2.0, -1.0, 1.0) == 1.0
    assert clamp(0.25, -1.0, 1.0) == 0.25
    assert clamp_teleop(9.0, -9.0, 4.0) == pytest.approx((0.5, -0.4, 1.0))
    assert DEFAULT_TELEOP_LIMITS.apply(-9.0, 9.0, -4.0) == pytest.approx(
        (-0.35, 0.4, -1.0)
    )
    with pytest.raises(ValueError):
        clamp(math.nan, -1.0, 1.0)
    with pytest.raises(ValueError):
        TeleopLimits(vx_min=1.0, vx_max=-1.0)
