from pathlib import Path

from vehicle_dashboard_gateway.safety import DASHBOARD_CMD_TOPIC


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[2]


def test_gateway_publisher_cannot_bypass_twist_mux():
    source = (PACKAGE_ROOT / 'vehicle_dashboard_gateway' / 'gateway.py').read_text()
    assert DASHBOARD_CMD_TOPIC == '/cmd_vel_dashboard'
    assert 'create_publisher(Twist, DASHBOARD_CMD_TOPIC' in source
    assert "create_publisher(Twist, '/cmd_vel'" not in source


def test_dashboard_mux_priority_is_between_navigation_and_physical_teleop():
    config = (
        REPOSITORY_ROOT
        / 'ros2_ws/src/vehicle_bringup/config/twist_mux.yaml'
    ).read_text()
    assert 'topic: /cmd_vel_navigation\n        timeout: 0.5\n        priority: 10' in config
    assert 'topic: /cmd_vel_dashboard\n        timeout: 0.5\n        priority: 50' in config
    assert 'topic: /cmd_vel_teleop\n        timeout: 0.5\n        priority: 100' in config
