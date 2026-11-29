"""Keep the operator map preview from adding another TF authority."""

import importlib.util
from pathlib import Path

import pytest


def test_saved_map_preview_is_a_map_server_without_tf_broadcasters():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    from launch_ros.actions import Node

    launch_file = Path(__file__).resolve().parents[1] / 'launch' / 'map_preview.launch.py'
    spec = importlib.util.spec_from_file_location('map_preview_launch', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    nodes = [
        action for action in module.generate_launch_description().entities
        if isinstance(action, Node)
    ]

    assert [(node.package, node.executable) for node in nodes] == [
        ('nav2_map_server', 'map_server'),
        ('nav2_lifecycle_manager', 'lifecycle_manager'),
    ]
    preview_parameters = nodes[0].parameters[0]
    assert preview_parameters['topic_name'] == '/operator/saved_map'
    assert preview_parameters['frame_id'] == 'map'
