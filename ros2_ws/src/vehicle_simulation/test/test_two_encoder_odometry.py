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

import importlib.util
from pathlib import Path
import sys
import unittest


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / 'vehicle_simulation' / 'two_encoder_odometry.py'
)
SPEC = importlib.util.spec_from_file_location('two_encoder_odometry', MODULE_PATH)
two_encoder_odometry = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = two_encoder_odometry
SPEC.loader.exec_module(two_encoder_odometry)


class TwoEncoderOdometryTest(unittest.TestCase):
    def make_odometry(self, **kwargs):
        return two_encoder_odometry.TwoEncoderGyroOdometry(
            wheel_radius_m=0.03,
            wheel_base_x_m=0.085,
            wheel_base_y_m=0.12,
            **kwargs,
        )

    def estimate_for_velocity(self, left_mps, right_mps, gyro_z, dt=0.1):
        odometry = self.make_odometry()
        odometry.update(0.0, 0.0, 0.0, 1.0, 1.0)
        return odometry.update(
            left_mps * dt / 0.03,
            right_mps * dt / 0.03,
            gyro_z,
            1.0 + dt,
            1.0 + dt,
        )

    def test_forward_uses_both_rear_encoders(self):
        estimate = self.estimate_for_velocity(1.0, 1.0, 0.0)

        self.assertAlmostEqual(estimate.x, 0.1)
        self.assertAlmostEqual(estimate.y, 0.0)
        self.assertAlmostEqual(estimate.yaw, 0.0)

    def test_strafe_rotation_and_diagonal_follow_firmware_kinematics(self):
        half_sum = 0.085 + 0.12
        cases = (
            ('strafe', 1.0, -1.0, 0.0, 0.0, 0.1),
            ('rotation', -half_sum * 0.5, half_sum * 0.5, 0.5, 0.0, 0.0),
            ('diagonal', 0.4, 0.0, 0.0, 0.02, 0.02),
        )
        for name, left_mps, right_mps, gyro_z, expected_x, expected_y in cases:
            with self.subTest(name=name):
                estimate = self.estimate_for_velocity(left_mps, right_mps, gyro_z)
                self.assertAlmostEqual(estimate.x, expected_x, places=6)
                self.assertAlmostEqual(estimate.y, expected_y, places=6)

    def test_missing_or_stale_imu_resets_encoder_baseline(self):
        odometry = self.make_odometry(max_imu_age_s=0.1)
        odometry.update(0.0, 0.0, 0.0, 1.0, 1.0)

        self.assertIsNone(odometry.update(1.0, 1.0, None, 1.1, None))
        self.assertIsNone(odometry.update(1.0, 1.0, 0.0, 1.2, 1.0))
        self.assertIsNone(odometry.update(1.0, 1.0, 0.0, 1.3, 1.3))
        estimate = odometry.update(2.0, 2.0, 0.0, 1.4, 1.4)

        self.assertIsNotNone(estimate)
        self.assertAlmostEqual(estimate.x, 0.03)

    def test_only_rear_encoder_joint_positions_are_selected(self):
        selected = two_encoder_odometry.rear_encoder_positions(
            ['front_left_wheel_joint', 'rear_right_wheel_joint',
             'front_right_wheel_joint', 'rear_left_wheel_joint'],
            [100.0, -2.0, -200.0, 1.0],
        )

        self.assertEqual(selected, (1.0, -2.0))
        self.assertIsNone(two_encoder_odometry.rear_encoder_positions(
            ['rear_left_wheel_joint'], [0.0],
        ))


if __name__ == '__main__':
    unittest.main()
