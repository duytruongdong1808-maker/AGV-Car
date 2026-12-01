"""Health polling must use wall time even when simulated time is paused."""

import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.parameter import Parameter  # noqa: E402

from vehicle_dashboard_gateway import gateway  # noqa: E402


def test_health_poll_runs_when_simulated_clock_is_paused(monkeypatch):
    """A paused simulator must not suspend wall-clock freshness polling."""
    calls = []

    class NoWebServer:
        launch_url = ''

        def __init__(self, **kwargs):
            pass

        def start(self):
            pass

        def stop(self):
            pass

    monkeypatch.setattr(gateway, 'DashboardWebServer', NoWebServer)
    monkeypatch.setattr(gateway.DashboardGateway, '_health_tick', lambda self: calls.append(1))
    rclpy.init()
    node = gateway.DashboardGateway()
    try:
        node.set_parameters([Parameter('use_sim_time', value=True)])
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(calls) >= 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
