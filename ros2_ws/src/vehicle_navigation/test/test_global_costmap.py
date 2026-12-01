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

"""The global costmap must contain the robot even when the SLAM map does not."""

from __future__ import annotations

from pathlib import Path

import yaml


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'nav2_mecanum.yaml'


def _global_costmap() -> dict:
    params = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    return params['global_costmap']['global_costmap']['ros__parameters']


def test_global_costmap_rolls_with_the_robot_instead_of_shrinking_to_the_map():
    # A 6 m LDS02RR sees only nearby walls when mapping starts, so the first
    # SLAM map can exclude the robot itself (the LiDAR sits ahead of
    # base_footprint). A costmap sized to that map leaves the start pose
    # outside its bounds and the planner aborts; a rolling window keeps the
    # robot inside and lets the planner cross unknown space.
    costmap = _global_costmap()
    assert costmap['rolling_window'] is True
    assert costmap['width'] >= 20 and costmap['height'] >= 20


def test_planner_may_cross_unknown_space():
    params = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    assert _global_costmap()['track_unknown_space'] is True
    assert params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is True
