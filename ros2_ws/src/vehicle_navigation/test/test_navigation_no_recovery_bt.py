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

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def test_active_goal_does_not_replan_or_run_recovery_motion():
    path = Path(__file__).resolve().parents[1] / 'config/navigation_no_recovery.xml'
    root = ET.parse(path).getroot()

    assert root.tag == 'root'
    behavior_tree = root.find('BehaviorTree')
    assert behavior_tree is not None
    assert [child.tag for child in behavior_tree] == ['Sequence']
    sequence = behavior_tree[0]
    assert [child.tag for child in sequence] == [
        'ComputePathToPose', 'FollowPath',
    ]
    assert sequence[0].attrib['planner_id'] == 'GridBased'
    assert sequence[1].attrib['controller_id'] == 'FollowPath'


def test_only_mvp_planner_and_behavior_trees_are_shipped():
    config = Path(__file__).resolve().parents[1] / 'config'
    planners = yaml.safe_load((config / 'nav2_mecanum.yaml').read_text())[
        'planner_server']['ros__parameters']
    assert planners['planner_plugins'] == ['GridBased']
    assert 'ExploreGridBased' not in planners
    assert {path.name for path in config.glob('*_nav.xml')} == set()
    assert (config / 'navigation_fixed_path.xml').is_file()
    assert (config / 'navigation_no_recovery.xml').is_file()
