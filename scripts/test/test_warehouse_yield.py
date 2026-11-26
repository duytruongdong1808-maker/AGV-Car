import math
import unittest

from warehouse_yield import (
    CART_SCAN_REFERENCE_FRAME,
    CartReleaseGate,
    cart_gate_returns,
    cart_position_tolerance,
)


class WarehouseYieldTest(unittest.TestCase):
    def test_scan_points_and_cart_ground_truth_share_the_map_frame(self):
        self.assertEqual(CART_SCAN_REFERENCE_FRAME, 'map')

    def test_cart_hit_does_not_correlate_with_local_odom_origin_offset(self):
        cart = (3.866, -0.630)
        distance = math.dist((2.8, -0.75), cart)
        world_angle = math.atan2(cart[1] + 0.75, cart[0] - 2.8)
        scan_angle = world_angle - 0.105

        world_frame_hit = cart_gate_returns(
            (distance,), scan_angle, 0.0, 0.05, 6.0,
            (2.8, -0.75, 0.105), cart, 0.24, 0.03,
        )
        robot_local_odom_hit = cart_gate_returns(
            (distance,), scan_angle, 0.0, 0.05, 6.0,
            (2.8, 0.25, 0.105), cart, 0.24, 0.03,
        )

        self.assertEqual(world_frame_hit, 1)
        self.assertEqual(robot_local_odom_hit, 0)

    def test_scan_uses_map_coordinates_and_filters_out_of_range_returns(self):
        # LiDAR at (2.8, 0.35), facing south. A range of sqrt(2) at 45°
        # reaches (3.8, -0.65), the cart's outbound edge in map/world.
        returns = cart_gate_returns(
            (math.sqrt(2), math.inf, math.nan, 0.01, 7.0),
            math.pi / 4, 0.0, 0.05, 6.0, (2.8, 0.35, -math.pi / 2),
            (3.8, -0.65), 0.24,
        )
        self.assertEqual(returns, 1)

    def test_static_scan_return_in_gate_does_not_count_as_cart(self):
        # This point is inside the gate box, but the live cart is elsewhere.
        returns = cart_gate_returns(
            (math.sqrt(2),), math.pi / 4, 0.0, 0.05, 6.0,
            (2.8, 0.35, -math.pi / 2), (4.7, -1.0), 0.24,
        )
        self.assertEqual(returns, 0)
        gate = CartReleaseGate()
        self.assertFalse(gate.observe(0.0, 0))
        self.assertFalse(gate.observe(0.2, 0))
        self.assertFalse(gate.observe(0.4, returns))
        self.assertFalse(gate.observe(0.6, returns))

    def test_invalid_scan_cannot_arm_the_gate(self):
        self.assertIsNone(cart_gate_returns(
            (math.nan, 0.01), 0.0, 0.01, 0.05, 6.0,
            (2.8, 0.35, 0.0), (3.8, -0.65), 0.24,
        ))

    def test_cart_scan_tolerance_accounts_for_timestamp_skew_and_lidar_noise(self):
        tolerance = cart_position_tolerance(10.0, 9.9, 0.14, 0.01)
        self.assertAlmostEqual(tolerance, 0.044)

    def test_stale_cart_pose_cannot_confirm_a_lidar_passage(self):
        self.assertIsNone(cart_position_tolerance(10.0, 9.8, 0.14, 0.01))

    def test_robot_waits_for_fresh_outbound_edge(self):
        gate = CartReleaseGate()
        observations = [(0.0, 5), (0.2, 5), (0.4, 0), (0.6, 0), (0.8, 4)]
        for stamp, returns in observations:
            self.assertFalse(gate.observe(stamp, returns))
        self.assertTrue(gate.observe(1.0, 4))

    def test_gap_or_invalid_sample_requires_a_new_outbound_edge(self):
        for gap, returns in ((0.2, None), (0.7, 4)):
            with self.subTest(gap=gap, returns=returns):
                gate = CartReleaseGate()
                self.assertFalse(gate.observe(0.0, 0))
                self.assertFalse(gate.observe(0.2, 0))
                self.assertFalse(gate.observe(0.4, 5))
                self.assertFalse(gate.observe(0.4 + gap, returns))
                self.assertFalse(gate.observe(0.6 + gap, 4))


if __name__ == '__main__':
    unittest.main()
