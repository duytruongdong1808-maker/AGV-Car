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

"""Tests for held-goal obstacle waits and conservative mission recovery."""

import pytest

from vehicle_dashboard_gateway.mission_manager import MissionManager


GOAL = {'x': 1.25, 'y': -0.75, 'yaw': 0.5}


def navigating_mission():
    mission = MissionManager(clearance_dwell_s=1.0)
    assert mission.start('mission-1', GOAL, source='navigation')
    assert mission.goal_accepted()
    return mission


def test_obstacle_wait_cancels_then_resumes_same_mission_goal():
    mission = navigating_mission()

    assert mission.obstacle_detected(now=10.0)
    assert mission.state == 'waiting_for_obstacle'
    assert mission.needs_cancel
    assert mission.cancellation_settled()
    assert mission.observe_clearance(
        valid=True, clear=True, now=10.0, observation_id=1,
    ) is False
    assert mission.state == 'waiting_for_obstacle'
    assert mission.observe_clearance(
        valid=True, clear=True, now=11.0, observation_id=2,
    ) is True
    assert mission.state == 'verifying_clearance'
    assert mission.begin_resume(readiness_ok=True)
    assert mission.state == 'resuming'
    assert mission.goal_accepted()
    assert mission.state == 'navigating'
    assert mission.mission_id == 'mission-1'
    assert mission.goal == GOAL


def test_missing_or_blocked_clearance_never_counts_as_clear():
    mission = navigating_mission()
    mission.obstacle_detected(now=0.0)
    mission.cancellation_settled()

    assert not mission.observe_clearance(
        valid=True, clear=False, now=1.0, observation_id=1,
    )
    assert not mission.observe_clearance(
        valid=False, clear=True, now=2.0, observation_id=2,
    )
    assert mission.state == 'fault'
    assert not mission.resume_allowed


@pytest.mark.parametrize(
    ('cause', 'terminal'),
    [
        ('stop', 'canceled'),
        ('cancel', 'canceled'),
        ('disarm', 'fault'),
        ('session_loss', 'fault'),
        ('stale_sensors', 'fault'),
        ('localization_loss', 'fault'),
        ('hardware_fault', 'fault'),
    ],
)
def test_safety_events_invalidate_auto_resume(cause, terminal):
    mission = navigating_mission()
    mission.obstacle_detected(now=0.0)

    mission.invalidate(cause, terminal_state=terminal)

    assert mission.state == terminal
    assert not mission.resume_allowed
    assert not mission.begin_resume(readiness_ok=True)


def test_pause_preserves_goal_for_explicit_resume_only():
    mission = navigating_mission()

    assert mission.pause()
    assert mission.state == 'paused'
    assert not mission.resume_allowed
    assert not mission.begin_resume(readiness_ok=True)
    assert mission.resume_explicit(readiness_ok=True)
    assert mission.state == 'resuming'
    assert mission.goal == GOAL
    assert mission.mission_id == 'mission-1'


def test_pause_cancels_active_action_before_explicit_resume():
    mission = navigating_mission()

    assert mission.pause()
    assert mission.needs_cancel
    assert not mission.resume_explicit(readiness_ok=True)
    assert mission.cancellation_settled()
    assert mission.resume_explicit(readiness_ok=True)


def test_pause_during_obstacle_wait_requires_clearance_and_explicit_resume():
    mission = navigating_mission()
    mission.obstacle_detected(now=0.0)
    mission.cancellation_settled()

    assert mission.pause()
    assert not mission.observe_clearance(
        valid=True, clear=True, now=1.0, observation_id=1,
    )
    assert mission.observe_clearance(
        valid=True, clear=True, now=2.0, observation_id=2,
    )
    assert mission.state == 'paused'
    assert not mission.resume_allowed
    assert not mission.resume_explicit(readiness_ok=True)
    assert mission.cancellation_settled()
    assert mission.resume_explicit(readiness_ok=True)
    assert mission.goal_accepted()
    assert mission.state == 'navigating'


def test_paused_mission_cannot_be_overwritten_by_a_new_mission():
    mission = navigating_mission()
    assert mission.pause()

    assert not mission.start('mission-2', GOAL, source='navigation')
    assert mission.mission_id == 'mission-1'


def test_blocked_observation_resets_clearance_dwell():
    mission = navigating_mission()
    mission.obstacle_detected(now=0.0)
    mission.cancellation_settled()
    assert not mission.observe_clearance(
        valid=True, clear=True, now=1.0, observation_id=1,
    )
    assert not mission.observe_clearance(
        valid=True, clear=False, now=1.5, observation_id=2,
    )
    assert not mission.observe_clearance(
        valid=True, clear=True, now=1.6, observation_id=3,
    )
    assert mission.observe_clearance(
        valid=True, clear=True, now=2.6, observation_id=4,
    )


def test_rejected_resubmission_blocks_without_reselecting_a_goal():
    mission = navigating_mission()
    mission.obstacle_detected(now=0.0)
    mission.cancellation_settled()
    mission.observe_clearance(valid=True, clear=True, now=0.0, observation_id=1)
    mission.observe_clearance(valid=True, clear=True, now=1.0, observation_id=2)
    mission.begin_resume(readiness_ok=True)

    assert not mission.goal_rejected('Nav2 rejected the resumed goal')
    assert mission.state == 'blocked'
    assert mission.goal == GOAL
