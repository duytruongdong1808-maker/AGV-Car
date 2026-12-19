"""Exercise the actual node without opening a socket or controlling hardware."""
import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.clock import ClockType
from vehicle_lidar import scan_node


@pytest.mark.parametrize("simulated", [False, True])
def test_poll_clock_preserves_ros_headers_and_sim_pause(monkeypatch, simulated):
    def inspect(node):
        timer = node.timer
        expected = ClockType.ROS_TIME if simulated else ClockType.STEADY_TIME
        assert timer.clock.clock_type == expected
        assert node.get_clock().clock_type == ClockType.ROS_TIME
        assert timer.timer_period_ns == 20_000_000
        if simulated:
            assert timer.clock is node.get_clock()

    monkeypatch.setattr(rclpy, "spin", inspect)
    args = ["--ros-args", "-p", f"use_sim_time:={str(simulated).lower()}"]
    assert scan_node.main(args) == 0
