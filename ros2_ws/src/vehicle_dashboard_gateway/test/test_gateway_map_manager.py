"""Verify the Gateway keeps live map ingestion without taking over RViz pose setup."""

import ast
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'


def test_gateway_does_not_manage_saved_map_loading_or_initial_pose():
    """RViz can publish standard initial poses without a Gateway RPC."""
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    names = {node.name for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
    literals = {
        node.value for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert names.isdisjoint({
        '_load_saved_map', '_set_initial_pose', '_map_operation_error',
        '_on_set_home_completed',
    })
    assert literals.isdisjoint({'/map_server/load_map', '/initialpose'})
    assert '_on_exploration_map_saved' not in names
    assert 'explore_auto_save_on_complete' not in literals
    assert names.isdisjoint({'_save_map', '_on_slam_graph', '_on_map_serialized'})
    assert literals.isdisjoint({
        '/slam_toolbox/save_map', '/slam_toolbox/serialize_map',
        '/slam_toolbox/graph_visualization',
    })
    assert '_on_map' in names and '_on_amcl_state' not in names



def test_gateway_keeps_stop_without_legacy_home_endpoints():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    literals = {
        node.value for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert not any(value.startswith('/robot/return_home') for value in literals)
    assert '/robot/navigation/stop' in literals


def test_gateway_has_no_autonomous_exploration_dispatch():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    names = {node.name for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
    literals = {
        node.value for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert names.isdisjoint({'_supervise_exploration', '_request_exploration_goal_cancel'})
    assert literals.isdisjoint({
        'start_exploration', 'pause_exploration', 'resume_exploration',
        'cancel_exploration', 'explore_enabled',
    })
    assert {'_on_map', '_send_navigation_goal', '_request_mission_goal_cancel'} <= names
