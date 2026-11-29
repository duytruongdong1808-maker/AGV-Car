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

import pytest
import yaml


@pytest.mark.parametrize(
    ('filename', 'planner_id'),
    [
        ('navigation_no_recovery.xml', 'GridBased'),
        ('exploration_nav.xml', 'ExploreGridBased'),
        ('return_home_nav.xml', 'ExploreGridBased'),
    ],
)
def test_active_goal_does_not_replan_or_run_recovery_motion(filename, planner_id):
    path = Path(__file__).resolve().parents[1] / 'config' / filename
    root = ET.parse(path).getroot()

    assert root.tag == 'root'
    behavior_tree = root.find('BehaviorTree')
    assert behavior_tree is not None
    assert [child.tag for child in behavior_tree] == ['Sequence']
    sequence = behavior_tree[0]
    assert [child.tag for child in sequence] == [
        'ComputePathToPose', 'FollowPath',
    ]
    assert sequence[0].attrib['planner_id'] == planner_id
    assert sequence[1].attrib['controller_id'] == 'FollowPath'


def test_return_home_planner_rejects_unknown_cells():
    path = Path(__file__).resolve().parents[1] / 'config' / 'nav2_mecanum.yaml'
    parameters = yaml.safe_load(path.read_text(encoding='utf-8'))
    planner = parameters['planner_server']['ros__parameters']['ExploreGridBased']

    assert planner['allow_unknown'] is False
