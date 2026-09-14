from vehicle_dashboard_gateway.safety import TeleopWatchdog


def test_watchdog_publishes_until_timeout_then_exactly_one_zero():
    watchdog = TeleopWatchdog(timeout=0.5)
    watchdog.heartbeat(10.0, (0.2, -0.1, 0.3), deadman=True)
    assert watchdog.poll(10.49) == (0.2, -0.1, 0.3)
    assert watchdog.poll(10.5) == (0.0, 0.0, 0.0)
    assert watchdog.poll(11.0) is None


def test_disconnect_or_deadman_release_stops_immediately():
    watchdog = TeleopWatchdog()
    watchdog.heartbeat(1.0, (0.5, 0.4, 1.0), deadman=True)
    watchdog.stop()
    assert watchdog.poll(1.01) == (0.0, 0.0, 0.0)
    assert watchdog.poll(1.02) is None

    watchdog.heartbeat(2.0, (0.5, 0.4, 1.0), deadman=True)
    watchdog.heartbeat(2.1, (0.5, 0.4, 1.0), deadman=False)
    assert watchdog.poll(2.1) == (0.0, 0.0, 0.0)
