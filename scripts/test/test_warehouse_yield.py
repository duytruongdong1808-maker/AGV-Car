import math
from pathlib import Path
import unittest

from warehouse_yield import (
    CART_SCAN_REFERENCE_FRAME,
    CartReleaseGate,
    cart_gate_returns,
    cart_position_tolerance,
    odom_to_world,
    world_to_odom,
)


class WarehouseYieldTest(unittest.TestCase):
    def test_warehouse_acceptance_uses_mecanum_omni_motion_model(self):
        script = Path(__file__).with_name('acceptance_warehouse.sh').read_text(
            encoding='utf-8',
        )

        self.assertIn('nav_motion_model:=Omni', script)
        self.assertIn('slam:=true', script)
        self.assertNotIn('slam:=false', script)
        self.assertNotIn('nav_motion_model:=DiffDrive', script)

    def test_scan_points_are_transformed_from_odom_to_gazebo_world(self):
        self.assertEqual(CART_SCAN_REFERENCE_FRAME, 'odom')
        self.assertEqual(world_to_odom(0.0, -1.0), (0.0, 0.0))
        self.assertEqual(odom_to_world(0.0, 0.0), (0.0, -1.0))

    def test_cart_hit_does_not_correlate_with_local_odom_origin_offset(self):
        cart = (3.866, -0.630)
        distance = math.dist((2.8, -0.75), cart)
        world_angle = math.atan2(cart[1] + 0.75, cart[0] - 2.8)
        scan_angle = world_angle - 0.105

        world_frame_hit = cart_gate_returns(
            (distance, distance, distance), scan_angle, 0.0, 0.05, 6.0,
            (2.8, -0.75, 0.105), cart, 0.24, 0.03,
        )
        robot_local_odom_hit = cart_gate_returns(
            (distance,), scan_angle, 0.0, 0.05, 6.0,
            (2.8, 0.25, 0.105), cart, 0.24, 0.03,
        )

        self.assertEqual(world_frame_hit, 3)
        self.assertIsNone(robot_local_odom_hit)

    def test_scan_uses_map_coordinates_and_filters_out_of_range_returns(self):
        # LiDAR at (2.8, 0.35), facing south. A range of sqrt(2) at 45°
        # reaches (3.8, -0.65), the cart's outbound edge in map/world.
        returns = cart_gate_returns(
            (math.sqrt(2), math.sqrt(2), math.sqrt(2), math.inf, math.nan, 0.01, 7.0),
            math.pi / 4, 0.0, 0.05, 6.0, (2.8, 0.35, -math.pi / 2),
            (3.8, -0.65), 0.24,
        )
        self.assertEqual(returns, 3)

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

    def test_cart_occluded_inside_gate_is_not_treated_as_clear(self):
        returns = cart_gate_returns(
            (6.0,), 0.0, 0.0, 0.05, 6.0,
            (2.8, 0.35, -math.pi / 2), (3.8, -0.65), 0.24,
        )
        self.assertIsNone(returns)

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

    def test_robot_waits_for_full_fresh_cart_passage(self):
        gate = CartReleaseGate()
        observations = [
            (0.0, 5), (0.2, 5),  # cart was already in the gate on arrival
            (0.4, 0), (0.6, 0),  # fresh clear baseline
            (0.8, 4), (1.0, 4),  # confirm cart entering the gate
            (1.2, 4),             # still in the gate; remain stopped
            (1.4, 0), (1.6, 0),  # confirm cart has cleared the gate
        ]
        for observation in observations[:-1]:
            self.assertFalse(gate.observe(*observation))
        self.assertTrue(gate.observe(*observations[-1]))

    def test_ambiguous_scan_cannot_erase_confirmed_cart_entry_or_count_as_clear(self):
        gate = CartReleaseGate()
        observations = [
            (0.0, 0), (0.2, 0),  # fresh clear baseline
            (0.4, 4), (0.6, 4),  # confirmed entry
            (0.8, None),          # weak/occluded scan is unknown, not clear
            (1.0, 0),             # first valid clear scan
            (1.2, 0),             # second valid clear scan releases the gate
        ]
        for observation in observations[:-1]:
            self.assertFalse(gate.observe(*observation))
        self.assertTrue(gate.observe(*observations[-1]))

    def test_explicit_reset_requires_a_new_clear_baseline_and_passage(self):
        gate = CartReleaseGate()
        for observation in ((0.0, 0), (0.2, 0), (0.4, 4), (0.6, 4)):
            self.assertFalse(gate.observe(*observation))

        gate.reset()  # e.g. the supposedly stationary robot unexpectedly moved
        observations = [
            (1.0, 0), (1.2, 0), (1.4, 4), (1.6, 4), (1.8, 0), (2.0, 0),
        ]
        for observation in observations[:-1]:
            self.assertFalse(gate.observe(*observation))
        self.assertTrue(gate.observe(*observations[-1]))

    def test_gap_or_invalid_sample_requires_a_new_outbound_edge(self):
        for gap, returns in ((0.2, None), (0.7, 4)):
            with self.subTest(gap=gap, returns=returns):
                gate = CartReleaseGate()
                bad_stamp = 0.4 + gap
                observations = [
                    (0.0, 0), (0.2, 0), (0.4, 5), (bad_stamp, returns),
                    (bad_stamp + 0.2, 0), (bad_stamp + 0.4, 0),
                    (bad_stamp + 0.6, 4), (bad_stamp + 0.8, 4),
                    (bad_stamp + 1.0, 0), (bad_stamp + 1.2, 0),
                ]
                for observation in observations[:-1]:
                    self.assertFalse(gate.observe(*observation))
                self.assertTrue(gate.observe(*observations[-1]))


if __name__ == '__main__':
    unittest.main()
