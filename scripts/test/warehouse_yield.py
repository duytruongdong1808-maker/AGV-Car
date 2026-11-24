"""LiDAR gate for the warehouse aisle, in odom metres from the start bay."""

import math


def cart_gate_returns(ranges, angle_min, angle_increment, range_min, range_max, pose):
    x, y, yaw = pose
    hits = 0
    received_valid_range = False
    for index, distance in enumerate(ranges):
        if not range_min <= distance <= range_max:
            continue
        received_valid_range = True
        angle = yaw + angle_min + index * angle_increment
        hit_x = x + distance * math.cos(angle)
        hit_y = y + distance * math.sin(angle)
        # Below the aisle, where the cart moves east and away from the crossing.
        if 3.55 <= hit_x <= 4.25 and -0.94 <= hit_y <= -0.40:
            hits += 1
    return hits if received_valid_range else None


class CartReleaseGate:
    def __init__(self):
        self.last_stamp = None
        self.clear_scans = 0
        self.occupied_scans = 0

    def observe(self, stamp, returns):
        # Require the leading edge of a passage, even if the cart was already
        # in the gate when the robot arrived. The simulated scan runs at 5 Hz.
        if returns is None or (
            self.last_stamp is not None and not 0.0 < stamp - self.last_stamp <= 0.35
        ):
            self.clear_scans = 0
            self.occupied_scans = 0
        self.last_stamp = stamp
        if returns is None:
            return False
        if returns < 3:
            self.clear_scans += 1
            self.occupied_scans = 0
            return False
        self.occupied_scans += 1
        return self.clear_scans >= 2 and self.occupied_scans >= 2
