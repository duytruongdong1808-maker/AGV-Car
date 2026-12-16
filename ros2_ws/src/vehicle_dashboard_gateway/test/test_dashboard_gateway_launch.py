import ast
import importlib.util
from pathlib import Path

import pytest


PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH = PACKAGE / 'launch/dashboard_gateway.launch.py'


def test_scan_tf_wait_has_a_separate_callback_group_and_worker():
    gateway = (PACKAGE / 'vehicle_dashboard_gateway/gateway.py').read_text(encoding='utf-8')

    assert 'self._scan_callback_group = MutuallyExclusiveCallbackGroup()' in gateway
    assert 'callback_group=self._scan_callback_group' in gateway
    assert 'MultiThreadedExecutor(num_threads=3)' in gateway


def test_gateway_launch_has_no_legacy_map_or_exploration_arguments():
    tree = ast.parse(LAUNCH.read_text(encoding='utf-8'))
    arguments = {
        node.args[0].value
        for node in ast.walk(tree)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
        and node.func.id == 'DeclareLaunchArgument'
    }
    assert arguments == {
        'robot_mode', 'transport', 'observe_only', 'use_sim_time',
        'lidar_radar_url', 'lidar_radar_token',
    }


def test_gateway_launch_creates_the_operator_node():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    from launch_ros.actions import Node

    spec = importlib.util.spec_from_file_location('dashboard_gateway_launch_under_test', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    nodes = [
        entity for entity in module.generate_launch_description().entities
        if isinstance(entity, Node)
    ]
    assert len(nodes) == 1
    assert nodes[0].node_package == 'vehicle_dashboard_gateway'
    assert nodes[0].node_executable == 'dashboard_gateway'
