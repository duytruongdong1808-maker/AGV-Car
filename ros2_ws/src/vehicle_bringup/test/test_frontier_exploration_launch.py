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

"""Check the integrated simulated Auto Mapping launch topology."""

import importlib.util
from pathlib import Path

import pytest


@pytest.fixture
def frontier_launch_module():
    """Load the installed ROS launch API and source launch file."""
    pytest.importorskip('ament_index_python.packages')
    pytest.importorskip('launch')
    path = Path(__file__).resolve().parents[1] / 'launch' / 'frontier_exploration.launch.py'
    spec = importlib.util.spec_from_file_location('frontier_exploration_launch', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'could not load launch module: {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_frontier_launch_owns_simulation_nav2_and_gateway(frontier_launch_module):
    """Keep the simulated exploration session inside one gateway authority."""
    from launch.actions import IncludeLaunchDescription

    description = frontier_launch_module.generate_launch_description()
    includes = [
        action for action in description.entities
        if isinstance(action, IncludeLaunchDescription)
    ]
    assert len(includes) == 2

    bringup = dict(includes[0].launch_arguments)
    arguments = ('sim', 'use_sim_time', 'slam', 'nav2', 'explore')
    assert {name: bringup[name] for name in arguments} == {
        'sim': 'true',
        'use_sim_time': 'true',
        'slam': 'true',
        'nav2': 'true',
        'explore': 'true',
    }

    gateway = dict(includes[1].launch_arguments)
    assert gateway['robot_mode'] == 'simulation'
    assert gateway['use_sim_time'] == 'true'
    assert gateway['explore_enabled'] == 'true'
    assert gateway['explore_auto_save_on_complete'] == 'false'
    assert gateway['explore_return_home_on_complete'] == 'false'
