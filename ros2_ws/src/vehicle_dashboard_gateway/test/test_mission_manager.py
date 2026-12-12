# Copyright 2026 OpenAI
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

"""Tests for terminal single-goal missions."""

import pytest

from vehicle_dashboard_gateway.mission_manager import MissionManager


GOAL = {'x': 1.25, 'y': -0.75, 'yaw': 0.5}


def navigating_mission():
    mission = MissionManager()
    assert mission.start('mission-1', GOAL, source='navigation')
    assert mission.goal_accepted()
    return mission


@pytest.mark.parametrize(('cause', 'terminal'), [
    ('stop', 'canceled'),
    ('cancel', 'canceled'),
    ('disarm', 'fault'),
    ('session_loss', 'fault'),
    ('stale_sensors', 'fault'),
    ('localization_loss', 'fault'),
    ('hardware_fault', 'fault'),
    ('mode_change', 'fault'),
])
def test_safety_event_is_terminal_until_a_new_goal(cause, terminal):
    mission = navigating_mission()
    mission.invalidate(cause, terminal_state=terminal)

    assert mission.state == terminal
    assert mission.snapshot()['resumeAllowed'] is False
    assert not mission.goal_accepted()
    assert mission.state == terminal

    assert mission.start('mission-2', GOAL, source='navigation')
    assert mission.state == 'planning'
    assert mission.mission_id == 'mission-2'


def test_an_active_goal_cannot_be_overwritten():
    mission = navigating_mission()
    assert not mission.start('mission-2', GOAL, source='navigation')
    assert mission.mission_id == 'mission-1'


def test_rejected_goal_is_terminal():
    mission = MissionManager()
    assert mission.start('mission-1', GOAL, source='navigation')
    assert not mission.goal_rejected('Nav2 rejected the goal')
    assert mission.state == 'blocked'
    assert mission.reason == 'Nav2 rejected the goal'
    assert mission.goal == GOAL
