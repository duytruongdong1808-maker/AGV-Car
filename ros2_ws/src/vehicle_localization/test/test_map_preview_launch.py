# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Keep the operator map preview from adding another TF authority."""

import ast
from pathlib import Path


def test_saved_map_preview_is_a_map_server_without_tf_broadcasters():
    launch_file = Path(__file__).resolve().parents[1] / 'launch' / 'map_preview.launch.py'
    tree = ast.parse(launch_file.read_text(encoding='utf-8'))
    nodes = [
        call for call in ast.walk(tree)
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Name)
        and call.func.id == 'Node'
    ]
    node_arguments = [
        {keyword.arg: keyword.value for keyword in node.keywords}
        for node in nodes
    ]

    assert [(
        ast.literal_eval(arguments['package']),
        ast.literal_eval(arguments['executable']),
    ) for arguments in node_arguments] == [
        ('nav2_map_server', 'map_server'),
        ('nav2_lifecycle_manager', 'lifecycle_manager'),
    ]
    preview_parameters = node_arguments[0]['parameters'].elts[0]
    parameter_values = {
        ast.literal_eval(key): value
        for key, value in zip(preview_parameters.keys, preview_parameters.values)
    }
    assert ast.literal_eval(parameter_values['topic_name']) == '/operator/saved_map'
    assert ast.literal_eval(parameter_values['frame_id']) == 'map'


def test_real_mapping_navigation_starts_only_live_slam_as_map_to_odom_authority():
    repository = Path(__file__).resolve().parents[4]
    mapping_launch = (
        repository / 'ros2_ws/src/vehicle_bringup/launch/robot_mapping.launch.py'
    ).read_text(encoding='utf-8')
    navigation_launch = (
        repository / 'ros2_ws/src/vehicle_navigation/launch/navigation.launch.py'
    ).read_text(encoding='utf-8')

    assert mapping_launch.count(
        "localization / 'launch' / 'slam.launch.py'",
    ) == 1
    assert "'localization.launch.py'" not in mapping_launch
    assert mapping_launch.count("'map_preview.launch.py'") == 1
    assert "package='nav2_amcl'" not in mapping_launch
    assert "'launch', 'navigation_launch.py'" in navigation_launch
    assert "'launch', 'bringup_launch.py'" not in navigation_launch
