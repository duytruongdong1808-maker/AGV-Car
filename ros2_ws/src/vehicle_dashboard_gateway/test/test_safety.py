from vehicle_dashboard_gateway.safety import TeleopSafety, TeleopWatchdog
from vehicle_dashboard_gateway.safety import RosFreshnessGate, TransformStampTracker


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


def test_stale_required_ros_stops_even_during_continued_heartbeats():
    safety = TeleopSafety(watchdog=TeleopWatchdog(timeout=0.45))
    fresh = {'odom': 0.0, 'map_to_base': 0.0, 'controller': 0.0}
    assert safety.heartbeat(0.0, (0.3, 0.0, 0.0), True, fresh) == ()
    assert safety.poll(0.1, fresh) == (0.3, 0.0, 0.0)

    missing = safety.heartbeat(0.46, (0.3, 0.0, 0.0), True, fresh)
    assert missing == ('odom', 'map_to_base', 'controller')
    assert safety.poll(0.46, fresh) == (0.0, 0.0, 0.0)

    # Further browser traffic cannot re-arm motion or repeatedly publish.
    assert safety.heartbeat(0.6, (0.3, 0.0, 0.0), True, fresh) == (
        'odom',
        'map_to_base',
        'controller',
    )
    assert safety.poll(0.6, fresh) is None


def test_gateway_watchdog_deadline_is_within_half_a_second():
    watchdog = TeleopWatchdog(timeout=0.45)
    watchdog.heartbeat(1.0, (0.2, 0.0, 0.0), deadman=True)
    assert watchdog.poll(1.44) == (0.2, 0.0, 0.0)
    assert watchdog.poll(1.451) == (0.0, 0.0, 0.0)


def test_repeated_buffered_transform_does_not_refresh_localization():
    tracker = TransformStampTracker()
    assert tracker.observe(12, 100)
    assert not tracker.observe(12, 100)
    assert tracker.observe(12, 101)


def test_display_source_freshness_tracks_pose_and_odometry_independently():
    gate = RosFreshnessGate()
    last_seen = {'odom': 9.8, 'map_to_base': 9.4, 'controller': 9.8}

    assert gate.is_fresh('odom', 10.0, last_seen)
    assert not gate.is_fresh('map_to_base', 10.0, last_seen)
    assert gate.missing(10.0, last_seen) == ('map_to_base',)
