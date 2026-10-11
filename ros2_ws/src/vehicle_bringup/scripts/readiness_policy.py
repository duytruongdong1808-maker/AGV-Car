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

"""ROS-independent freshness policy for readiness-gate LaserScan input."""

from __future__ import annotations

import math
from numbers import Real
from typing import Iterable


SCAN_FRESHNESS_TIMEOUT_SECONDS = 1.5


def _finite_number(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    return math.isfinite(float(value))


def usable_scan(
    ranges: Iterable[Real],
    angle_min: Real,
    angle_max: Real,
    angle_increment: Real,
    range_min: Real,
    range_max: Real,
) -> bool:
    """Return true for well-formed scans with a range or no-return sample."""
    metadata = (angle_min, angle_max, angle_increment, range_min, range_max)
    if not all(_finite_number(value) for value in metadata):
        return False
    if range_min < 0.0 or range_max <= 0.0 or range_min > range_max:
        return False

    try:
        return any(
            (
                _finite_number(value) and range_min <= value <= range_max
            )
            or (
                isinstance(value, Real)
                and not isinstance(value, bool)
                and math.isinf(float(value))
                and value > 0.0
            )
            for value in ranges
        )
    except (TypeError, ValueError):
        return False


class ScanFreshness:
    """Remember only the monotonic receipt time of the last usable scan."""

    def __init__(self, timeout_seconds: float = SCAN_FRESHNESS_TIMEOUT_SECONDS):
        if (
            isinstance(timeout_seconds, bool)
            or not math.isfinite(timeout_seconds)
            or timeout_seconds <= 0.0
        ):
            raise ValueError('scan freshness timeout must be finite and positive')
        self.timeout_seconds = timeout_seconds
        self.last_usable_scan_at: float | None = None

    def observe(
        self,
        received_at: float,
        ranges: Iterable[Real],
        angle_min: Real,
        angle_max: Real,
        angle_increment: Real,
        range_min: Real,
        range_max: Real,
    ) -> bool:
        if not _finite_number(received_at) or not usable_scan(
            ranges,
            angle_min,
            angle_max,
            angle_increment,
            range_min,
            range_max,
        ):
            return False
        self.last_usable_scan_at = float(received_at)
        return True

    def is_fresh(self, now: float) -> bool:
        if not _finite_number(now) or self.last_usable_scan_at is None:
            return False
        age = float(now) - self.last_usable_scan_at
        return 0.0 <= age <= self.timeout_seconds
