"""Geometry regression tests for the navigation acceptance checker."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from validate_nav_goal import _footprint_intersects_box


def test_centered_footprint_intersects_obstacle():
    assert _footprint_intersects_box(
        1.4, 0.0, 0.0, 1.4, 0.0, 0.225, 0.4
    )


def test_rotated_aabb_overlap_without_actual_footprint_contact():
    # The old axis-aligned projection reported a collision at this pose even
    # though the oriented rectangle clears the obstacle by more than 0.02 m.
    assert not _footprint_intersects_box(
        1.852,
        -0.614,
        math.radians(60.0),
        1.4,
        0.0,
        0.225,
        0.4,
    )
