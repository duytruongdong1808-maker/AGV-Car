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

"""Build planar odometry covariance matrices."""

import math


def planar_covariance(variances: list[float]) -> list[float]:
    """Set the x, y and yaw variances and mark unmeasured axes uncertain."""
    if len(variances) != 3 or any(
        type(v) not in (int, float) or not math.isfinite(v) or v <= 0
        for v in variances
    ):
        raise ValueError('Planar variances must contain three finite positive numbers')
    covariance = [0.0] * 36
    for axis, variance in zip((0, 1, 5), variances):
        covariance[axis * 6 + axis] = float(variance)
    for axis in (2, 3, 4):
        covariance[axis * 6 + axis] = 1e6
    return covariance
