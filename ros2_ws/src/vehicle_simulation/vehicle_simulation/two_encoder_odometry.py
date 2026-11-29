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

"""Two rear wheel encoder and gyro odometry used by the Digital Twin."""

from dataclasses import dataclass
import math


@dataclass(frozen=True, slots=True)
class OdometryEstimate:
    stamp_s: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


def rear_encoder_positions(names: list[str], positions: list[float]) -> tuple[float, float] | None:
    """Read only the two encoder-equipped wheel joints from JointState."""
    if len(names) != len(positions):
        return None
    values: dict[str, float] = {}
    for name, position in zip(names, positions):
        if name not in {'rear_left_wheel_joint', 'rear_right_wheel_joint'}:
            continue
        if type(position) not in (int, float) or not math.isfinite(position):
            return None
        values[name] = float(position)
    if set(values) != {'rear_left_wheel_joint', 'rear_right_wheel_joint'}:
        return None
    return values['rear_left_wheel_joint'], values['rear_right_wheel_joint']


class TwoEncoderGyroOdometry:
    """
    Integrate rear-left/rear-right joint positions with IMU gyro Z.

    Gazebo joint angles stand in for the two physical encoder channels. The
    model does not claim to reproduce encoder tick quantization because the
    repository has no verified wheel ticks-per-revolution value.
    """

    def __init__(
        self,
        *,
        wheel_radius_m: float,
        wheel_base_x_m: float,
        wheel_base_y_m: float,
        max_imu_age_s: float = 0.1,
        max_sample_interval_s: float = 0.1,
    ) -> None:
        values = (
            wheel_radius_m, wheel_base_x_m, wheel_base_y_m,
            max_imu_age_s, max_sample_interval_s,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError('odometry parameters must be finite')
        if (
            wheel_radius_m <= 0.0
            or wheel_base_x_m <= 0.0
            or wheel_base_y_m <= 0.0
            or max_imu_age_s <= 0.0
            or max_sample_interval_s <= 0.0
        ):
            raise ValueError('odometry geometry and freshness limits must be positive')
        self._wheel_radius_m = wheel_radius_m
        self._half_sum_m = wheel_base_x_m + wheel_base_y_m
        self._max_imu_age_s = max_imu_age_s
        self._max_sample_interval_s = max_sample_interval_s
        self._previous_sample: tuple[float, float, float] | None = None
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0

    def reset_baseline(self) -> None:
        """Require a new paired sensor baseline after missing/stale input."""
        self._previous_sample = None

    def update(
        self,
        rear_left_position_rad: float,
        rear_right_position_rad: float,
        gyro_z_radps: float | None,
        stamp_s: float,
        imu_stamp_s: float | None,
    ) -> OdometryEstimate | None:
        values = (rear_left_position_rad, rear_right_position_rad, stamp_s)
        if (
            gyro_z_radps is None
            or imu_stamp_s is None
            or not all(
                type(value) in (int, float) and math.isfinite(value)
                for value in values + (gyro_z_radps, imu_stamp_s)
            )
        ):
            self._previous_sample = None
            return None

        imu_age_s = stamp_s - imu_stamp_s
        if (
            imu_age_s < -1e-9
            or imu_age_s > self._max_imu_age_s + 1e-9
        ):
            self._previous_sample = None
            return None

        if self._previous_sample is None:
            self._previous_sample = (
                float(stamp_s), float(rear_left_position_rad),
                float(rear_right_position_rad),
            )
            return None

        previous_stamp_s, previous_left, previous_right = self._previous_sample
        dt = stamp_s - previous_stamp_s
        if dt <= 0.0 or dt > self._max_sample_interval_s + 1e-9:
            self._previous_sample = (
                float(stamp_s), float(rear_left_position_rad),
                float(rear_right_position_rad),
            )
            return None

        rear_left_velocity = (
            (rear_left_position_rad - previous_left) * self._wheel_radius_m / dt
        )
        rear_right_velocity = (
            (rear_right_position_rad - previous_right) * self._wheel_radius_m / dt
        )
        wz = float(gyro_z_radps)
        vx = (rear_left_velocity + rear_right_velocity) / 2.0
        vy = (rear_left_velocity - rear_right_velocity) / 2.0 + self._half_sum_m * wz

        theta_mid = self._yaw + 0.5 * wz * dt
        self._x += (vx * math.cos(theta_mid) - vy * math.sin(theta_mid)) * dt
        self._y += (vx * math.sin(theta_mid) + vy * math.cos(theta_mid)) * dt
        self._yaw = math.atan2(
            math.sin(self._yaw + wz * dt), math.cos(self._yaw + wz * dt),
        )
        self._previous_sample = (
            float(stamp_s), float(rear_left_position_rad),
            float(rear_right_position_rad),
        )
        return OdometryEstimate(
            stamp_s=float(stamp_s), x=self._x, y=self._y, yaw=self._yaw,
            vx=vx, vy=vy, wz=wz,
        )
