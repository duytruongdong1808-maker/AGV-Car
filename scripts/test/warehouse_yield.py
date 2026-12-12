"""LiDAR gate for the warehouse aisle, in map/world metres."""

import math


GATE_X_MIN = 3.55
GATE_X_MAX = 4.25
GATE_Y_MIN = -0.94
GATE_Y_MAX = -0.40
# Gazebo spawn is (0, -1, yaw 0); the simulated wheel odometry starts at zero.
WORLD_FROM_ODOM_Y = -1.0
CART_SCAN_REFERENCE_FRAME = 'odom'


def world_to_odom(x, y):
    return x, y - WORLD_FROM_ODOM_Y


def odom_to_world(x, y):
    return x, y + WORLD_FROM_ODOM_Y
CART_SCAN_MAX_SKEW_S = 0.15
SIMULATED_LIDAR_RANGE_NOISE_STDDEV_M = 0.01


def cart_position_tolerance(scan_stamp, cart_stamp, cart_speed, range_noise_stddev):
    """Return a derived position tolerance, or None for a stale cart pose."""
    stamp_skew = abs(scan_stamp - cart_stamp)
    if stamp_skew > CART_SCAN_MAX_SKEW_S:
        return None
    return cart_speed * stamp_skew + 3.0 * range_noise_stddev


def cart_gate_returns(
    ranges, angle_min, angle_increment, range_min, range_max, pose,
    cart_position, cart_radius, position_tolerance=0.0,
):
    """Count scan endpoints on the live cart while its center is in the gate.

    The cart odometry is test-only Gazebo ground truth. ``pose`` must be
    expressed in the same map/world frame as cart odometry. Correlating scan
    returns against the cart prevents fixed rack returns from releasing the
    simulated robot. Invalid scans and weak/occluded echoes while the cart is
    in the gate return ``None`` (unknown); zero means a valid clear scan with
    the cart outside the gate.
    """
    x, y, yaw = pose
    cart_x, cart_y = cart_position
    hits = 0
    received_valid_range = False
    cart_in_gate = (
        GATE_X_MIN <= cart_x <= GATE_X_MAX
        and GATE_Y_MIN <= cart_y <= GATE_Y_MAX
    )
    cart_scan_radius = cart_radius + position_tolerance
    for index, distance in enumerate(ranges):
        if not range_min <= distance <= range_max:
            continue
        received_valid_range = True
        if not cart_in_gate:
            continue
        angle = yaw + angle_min + index * angle_increment
        hit_x = x + distance * math.cos(angle)
        hit_y = y + distance * math.sin(angle)
        if math.hypot(hit_x - cart_x, hit_y - cart_y) <= cart_scan_radius:
            hits += 1
    if not received_valid_range:
        return None
    if cart_in_gate and hits < 3:
        # Missing/weak echoes while ground truth says the cart is in the gate
        # are ambiguous (occlusion or a scan dropout), not a safe clear.
        return None
    return hits


class CartReleaseGate:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_stamp = None
        self.clear_scans = 0
        self.occupied_scans = 0
        self.passage_seen = False

    def observe(self, stamp, returns):
        # Require a fresh clear baseline, a confirmed cart entry, and then two
        # clear scans after it exits. This avoids sending the robot into the
        # crossing while the cart is still occupying it. Gazebo scans at 5 Hz.
        if (self.last_stamp is not None
                and not 0.0 < stamp - self.last_stamp <= 0.35):
            self.reset()
        self.last_stamp = stamp
        if returns is None:
            # Unknown is never evidence that the cart cleared. Once two
            # occupied scans confirmed entry, preserve that fact through a
            # weak/occluded echo and wait for two later, valid clear scans.
            self.clear_scans = 0
            if not self.passage_seen:
                self.occupied_scans = 0
            return False
        if returns < 3:
            self.clear_scans += 1
            self.occupied_scans = 0
            if self.passage_seen and self.clear_scans >= 2:
                return True
            return False
        if self.passage_seen:
            self.clear_scans = 0
            return False
        if self.clear_scans < 2:
            self.clear_scans = 0
            self.occupied_scans = 0
            return False
        self.occupied_scans += 1
        if self.occupied_scans >= 2:
            self.passage_seen = True
            self.clear_scans = 0
        return False
