"""Unit tests for map/TF readiness dimensions."""

import struct
from types import SimpleNamespace

import validate_map_tf as MODULE
from validate_map_tf import map_dimension_failures


def test_physical_map_extent_threshold_is_independent_of_grid_resolution():
    """The Corner coverage gate represents the same metres at either grid size."""
    minimum = {'min_width_m': 1.8, 'min_height_m': 3.51}

    assert map_dimension_failures(
        SimpleNamespace(width=60, height=117, resolution=0.03), **minimum,
    ) == []
    assert map_dimension_failures(
        SimpleNamespace(width=36, height=71, resolution=0.05), **minimum,
    ) == []


def test_physical_map_extent_still_rejects_coverage_below_original_requirement():
    """A 3.50 m map must not pass the preserved 3.51 m Corner gate."""
    failures = map_dimension_failures(
        SimpleNamespace(width=36, height=70, resolution=0.05),
        min_width_m=1.8,
        min_height_m=3.51,
    )

    assert failures == ['map height >= 3.510 m (got 3.500 m)']


def test_physical_extent_accepts_ros_float32_resolution_at_original_threshold():
    """Map resolution is float32, so exact 3 cm extent rounds down."""
    resolution = struct.unpack('f', struct.pack('f', 0.03))[0]
    failures = map_dimension_failures(
        SimpleNamespace(width=60, height=117, resolution=resolution),
        min_width_m=1.8,
        min_height_m=3.51,
    )

    assert failures == []


def test_physical_extent_rejects_invalid_resolution():
    """A malformed OccupancyGrid cannot satisfy a physical size threshold."""
    failures = map_dimension_failures(
        SimpleNamespace(width=36, height=71, resolution=float('nan')),
        min_width_m=1.8,
        min_height_m=3.51,
    )

    assert failures == ['map resolution > 0']


def test_initial_challenge_extents_keep_the_original_physical_coverage():
    """The 60x30 initial map gate also scales from the original 3 cm grid."""
    minimum = {'min_width_m': 1.8, 'min_height_m': 0.9}

    assert map_dimension_failures(
        SimpleNamespace(width=60, height=30, resolution=0.03), **minimum,
    ) == []
    assert map_dimension_failures(
        SimpleNamespace(width=36, height=18, resolution=0.05), **minimum,
    ) == []
    assert map_dimension_failures(
        SimpleNamespace(width=35, height=18, resolution=0.05), **minimum,
    ) == ['map width >= 1.800 m (got 1.750 m)']


def test_map_quality_validator_is_available_for_corner_readiness_gate():
    """The map/TF readiness tool must inspect OccupancyGrid content and pose."""
    assert callable(getattr(MODULE, 'map_quality_failures', None))

    info = SimpleNamespace(width=3, height=3, resolution=0.05)
    unknown = [-1] * 9
    failures = MODULE.map_quality_failures(
        info,
        unknown,
        origin=(0.0, 0.0, 0.0),
        pose_xy=(0.075, 0.075),
    )
    assert 'map has no known-free coverage' in failures
    assert 'map has no observed occupied/free boundary' in failures


def test_map_quality_requires_robot_inside_known_free_cell_and_observed_wall():
    """A bounding box alone cannot make an unknown or mislocated map ready."""
    info = SimpleNamespace(width=3, height=3, resolution=0.05)
    cells = [
        -1, 100, -1,
        0, 0, -1,
        -1, -1, -1,
    ]
    origin = (1.0, 2.0, 0.0)

    assert MODULE.map_quality_failures(
        info, cells, origin=origin, pose_xy=(1.075, 2.075),
    ) == []
    assert 'robot pose lies outside map bounds' in MODULE.map_quality_failures(
        info, cells, origin=origin, pose_xy=(3.0, 2.0),
    )
    assert 'robot pose is not in a known-free map cell' in MODULE.map_quality_failures(
        info, cells, origin=origin, pose_xy=(1.075, 2.025),
    )


def test_map_quality_uses_rotated_origin_for_robot_cell_lookup():
    """A map yaw rotates the robot pose back into grid-local coordinates."""
    info = SimpleNamespace(width=3, height=3, resolution=0.05)
    cells = [
        0, 0, -1,
        0, 100, -1,
        -1, -1, -1,
    ]
    # Local cell center (0.025, 0.025), rotated +90 degrees at (2, 3).
    failures = MODULE.map_quality_failures(
        info,
        cells,
        origin=(2.0, 3.0, 1.5707963267948966),
        pose_xy=(1.975, 3.025),
    )

    assert failures == []


def test_map_quality_rejects_malformed_occupancy_array():
    """A truncated grid payload cannot be accepted as observed coverage."""
    info = SimpleNamespace(width=3, height=3, resolution=0.05)

    failures = MODULE.map_quality_failures(
        info,
        [0] * 8,
        origin=(0.0, 0.0, 0.0),
        pose_xy=(0.025, 0.025),
    )

    assert failures == ['occupancy data length does not match map dimensions']
