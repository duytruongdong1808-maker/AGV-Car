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

"""Decide when AMCL is too uncertain to keep driving a Nav2 goal."""

from __future__ import annotations

import math


class LocalizationPolicy:
    """Trip after the pose stays uncertain for hold_s; clear with hysteresis."""

    def __init__(self, max_xy_std_m: float = 0.5, max_yaw_std_rad: float = 0.4,
                 hold_s: float = 1.0, settle_timeout_s: float = 10.0) -> None:
        self.max_xy_std_m = max_xy_std_m
        self.max_yaw_std_rad = max_yaw_std_rad
        self.hold_s = hold_s
        self.settle_timeout_s = settle_timeout_s
        self.lost = False
        self._uncertain_since: float | None = None
        self._settle_until: float | None = None

    @property
    def refuse_goals(self) -> bool:
        """Report whether new goals should be cancelled."""
        return self.lost

    def on_initial_pose(self, now: float) -> None:
        """Clear the lost state and give AMCL time to converge."""
        self.lost = False
        self._uncertain_since = None
        self._settle_until = now + self.settle_timeout_s

    @staticmethod
    def spread(covariance) -> tuple[float, float]:
        """Return (xy std [m], yaw std [rad]) from a 6x6 row-major covariance."""
        xy = math.sqrt(max(covariance[0], 0.0) + max(covariance[7], 0.0))
        yaw = math.sqrt(max(covariance[35], 0.0))
        return xy, yaw

    def update(self, now: float, covariance) -> bool:
        """Observe one pose; return True on the transition into lost."""
        xy, yaw = self.spread(covariance)
        if not (math.isfinite(xy) and math.isfinite(yaw)):
            xy = yaw = math.inf
        uncertain = xy > self.max_xy_std_m or yaw > self.max_yaw_std_rad
        if self._settle_until is not None:
            if uncertain and now < self._settle_until:
                return False
            self._settle_until = None
        if not uncertain:
            self._uncertain_since = None
            # Recover only well inside the limits, so a pose hovering at the
            # threshold does not toggle.
            if xy < 0.7 * self.max_xy_std_m and yaw < 0.7 * self.max_yaw_std_rad:
                self.lost = False
            return False
        if self._uncertain_since is None:
            self._uncertain_since = now
        if not self.lost and now - self._uncertain_since >= self.hold_s:
            self.lost = True
            return True
        return False
