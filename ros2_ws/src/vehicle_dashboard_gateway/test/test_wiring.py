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


def test_auto_topic_is_latched_and_starts_manual_on_both_ends():
    gateway = (PACKAGE_ROOT / 'vehicle_dashboard_gateway/gateway.py').read_text()
    bridge = (REPOSITORY_ROOT / (
        'ros2_ws/src/vehicle_robot_link/vehicle_robot_link/drive_bridge.py'
    )).read_text()
    assert "self.drive_mode = 'manual'" in gateway
    assert "create_publisher(Bool, '/robot/drive/auto', map_qos)" in gateway
    assert 'self._drive_auto_publisher.publish(Bool(data=False))' in gateway
    assert 'depth=1' in gateway
    assert 'durability=DurabilityPolicy.TRANSIENT_LOCAL' in gateway
    assert "Bool, '/robot/drive/auto', self._on_auto" in bridge
    assert 'QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)' in bridge
    assert 'self._link.set_auto(message.data)' in bridge


def test_dashboard_gateway_exposes_the_shared_operator_ros_api():
    gateway = (PACKAGE_ROOT / 'vehicle_dashboard_gateway/gateway.py').read_text()
    assert "ClaimOperator, '/robot/operator/claim'" in gateway
    assert "RenewOperator, '/robot/operator/renew'" in gateway
    assert "ReleaseOperator, '/robot/operator/release'" in gateway
    assert "OperatorCommand, '/robot/operator/command'" in gateway
    assert "'/robot/operator/state'" in gateway
    assert "'/robot/operator/replies'" in gateway
    assert 'self._operator_sessions.authorize' in gateway
    assert 'vehicle_operator_interfaces' in (PACKAGE_ROOT / 'package.xml').read_text()


def test_gateway_keeps_live_map_without_saved_map_manager_publisher():
    gateway = (PACKAGE_ROOT / 'vehicle_dashboard_gateway/gateway.py').read_text()
    assert "OccupancyGrid, '/map', self._on_map" in gateway
    assert "'/robot/operator/map_manager'" not in gateway


def test_simulated_gateway_polls_same_five_servers_as_nav_supervisor():
    gateway = (PACKAGE_ROOT / 'vehicle_dashboard_gateway/gateway.py').read_text()
    assert 'servers = SINGLE_GOAL_NODES' in gateway
    assert 'EXPLORATION_NAV2_LIFECYCLE_NODES' not in gateway
