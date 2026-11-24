"""Check motion acceptance against deterministic stamped odometry samples."""

import math
import unittest

from validate_mecanum_motion import CASES, PoseSample, evaluate_motion, matching_wheel_sample


def trajectory(vx=0.0, vy=0.0, wz=0.0, heading=0.0):
    return [
        PoseSample(
            1_000_000_000 + tick * 100_000_000,
            tick / 10 * vx,
            tick / 10 * vy,
            math.remainder(heading + tick / 10 * wz, math.tau),
        )
        for tick in range(41)
    ]


class MotionValidationTest(unittest.TestCase):
    def test_threshold_rejects_slow_forward_motion(self):
        for speed, expected in ((0.30, True), (0.224, False)):
            with self.subTest(speed=speed):
                truth = trajectory(vx=speed)
                wheel = trajectory(vx=0.30)
                passed, _ = evaluate_motion(CASES[0], truth, wheel[0], wheel[-1])
                self.assertEqual(passed, expected)

    def test_initial_heading_sets_body_frame(self):
        truth = trajectory(vy=0.30, heading=math.pi / 2)
        wheel = trajectory(vx=0.30)
        passed, _ = evaluate_motion(CASES[0], truth, wheel[0], wheel[-1])
        self.assertTrue(passed)

    def test_yaw_crosses_angle_boundary_with_correct_direction(self):
        truth = trajectory(wz=0.50, heading=3.0)
        passed, _ = evaluate_motion(CASES[3], truth, truth[0], truth[-1])
        self.assertTrue(passed)

    def test_yaw_over_half_turn_does_not_pass_as_opposite_rotation(self):
        truth = trajectory(wz=1.0)
        passed, _ = evaluate_motion(CASES[4], truth, truth[0], truth[-1])
        self.assertFalse(passed)

    def test_diagonal_requires_wheel_travel_to_agree_with_ground_truth(self):
        truth = trajectory(vx=0.20, vy=0.20)
        wheel = trajectory(vx=0.50, vy=0.50)
        passed, _ = evaluate_motion(CASES[5], truth, wheel[0], wheel[-1])
        self.assertFalse(passed)

    def test_missing_or_stale_wheel_samples_fail_measurement(self):
        truth = trajectory(vx=0.20, vy=0.20)
        for end, error in ((None, 'missing.*wheel'), (truth[-4], 'stale.*wheel')):
            with self.subTest(end=end), self.assertRaisesRegex(ValueError, error):
                evaluate_motion(CASES[5], truth, truth[0], end)

    def test_wheel_matching_ignores_receive_order_and_rejects_stale_history(self):
        truth = PoseSample(5_000_000_000, 0.0, 0.0, 0.0)
        before = PoseSample(4_950_000_000, 0.0, 0.0, 0.0)
        after = PoseSample(5_020_000_000, 0.0, 0.0, 0.0)
        stale = PoseSample(5_231_000_000, 0.0, 0.0, 0.0)
        self.assertEqual(matching_wheel_sample(truth, [after, before, stale]), after)
        self.assertIsNone(matching_wheel_sample(truth, [stale]))

    def test_invalid_ground_truth_pose_fails_measurement(self):
        truth = trajectory(vx=0.30)
        truth[5] = PoseSample(truth[5].stamp_ns, math.nan, 0.0, 0.0)
        with self.assertRaisesRegex(ValueError, 'invalid.*ground truth'):
            evaluate_motion(CASES[0], truth, truth[0], truth[-1])

    def test_gap_in_ground_truth_fails_measurement(self):
        truth = trajectory(vx=0.30)
        wheel = truth[0], truth[-1]
        del truth[10:14]
        with self.assertRaisesRegex(ValueError, 'ground truth.*gap'):
            evaluate_motion(CASES[0], truth, *wheel)


if __name__ == '__main__':
    unittest.main()
