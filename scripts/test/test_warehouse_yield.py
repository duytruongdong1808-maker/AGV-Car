import math
import unittest

from warehouse_yield import CartReleaseGate, cart_gate_returns


class WarehouseYieldTest(unittest.TestCase):
    def test_scan_uses_odom_coordinates_and_filters_out_of_range_returns(self):
        # LiDAR at (2.8, 0.35), facing south. A range of sqrt(2) at 45°
        # reaches (3.8, -0.65), the cart's outbound edge in odom.
        returns = cart_gate_returns(
            (math.sqrt(2), math.inf, math.nan, 0.01, 7.0),
            math.pi / 4, 0.0, 0.05, 6.0, (2.8, 0.35, -math.pi / 2),
        )
        self.assertEqual(returns, 1)

    def test_invalid_scan_cannot_arm_the_gate(self):
        self.assertIsNone(cart_gate_returns(
            (math.nan, 0.01), 0.0, 0.01, 0.05, 6.0, (2.8, 0.35, 0.0),
        ))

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
