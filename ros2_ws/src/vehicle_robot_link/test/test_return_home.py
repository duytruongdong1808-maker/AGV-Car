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

"""Exercise the return-home policy with a deterministic wall clock."""

import pytest

from vehicle_robot_link.return_home import ReturnHomePolicy


HOME = {'x': 1.0, 'y': 2.0, 'yaw': 0.5}


def test_l1_starts_at_five_seconds_and_keeps_the_first_armed_pose():
    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=False, pose=HOME)
    assert policy.update(4.9, armed=True, present=False) is None
    assert policy.update(5, armed=True, present=False) == 'l1'
    assert policy.start('l1') is None
    assert policy.state() == {'version': 1, 'home': HOME, 'returning': True, 'reason': 'l1'}
    assert policy.speed_limit == 50.0
    assert policy.take_goal() == HOME
    assert policy.take_goal() is None
    policy.update(6, armed=False, present=False)
    policy.update(7, armed=True, present=True, pose={'x': 9, 'y': 0, 'yaw': 0})
    assert policy.home == HOME


def test_arm_without_a_map_pose_records_home_on_the_next_arm():
    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=True, pose=None)
    assert policy.home is None
    policy.update(1, armed=False, present=True)
    policy.update(2, armed=True, present=True, pose=HOME)
    assert policy.home == HOME
    policy.update(3, armed=False, present=True)
    policy.update(4, armed=True, present=True, pose={'x': 9, 'y': 0, 'yaw': 0})
    assert policy.home == HOME


@pytest.mark.parametrize('metrics', [{'loss': 0.31}, {'rtt_ms_p95': 301}])
def test_l2_needs_three_continuous_seconds(metrics):
    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=True, pose=HOME, **metrics)
    assert policy.update(2.9, armed=True, present=True, **metrics) is None
    assert policy.update(3, armed=True, present=True, loss=0.3, rtt_ms_p95=300) is None
    assert policy.update(4, armed=True, present=True, **metrics) is None
    assert policy.update(6.9, armed=True, present=True, **metrics) is None
    assert policy.update(7, armed=True, present=True, **metrics) == 'l2'


def test_disarmed_time_does_not_count_and_missing_home_cannot_start():
    policy = ReturnHomePolicy()
    for now in (0, 3, 10):
        assert policy.update(now, armed=False, present=False, loss=0.5) is None
    assert policy.update(11, armed=True, present=False, loss=0.5) is None
    assert policy.update(14, armed=True, present=False, loss=0.5) == 'l2'
    assert policy.start('l2') == 'No home pose is set'
    assert policy.update(16, armed=True, present=False, loss=0.5, pose=HOME) is None
    assert not policy.returning
    assert policy.speed_limit == 100.0
    assert policy.take_goal() is None
    assert policy.home is None
    policy.set_home(HOME)
    assert policy.start('manual') is None


@pytest.mark.parametrize('end', ['cancel', 'disarm', 'ps4_takeover', 'ps4_estop', 'succeeded'])
def test_ending_return_restores_speed_and_does_not_restart_in_same_outage(end):
    policy = ReturnHomePolicy()
    policy.update(0, armed=True, present=False, loss=0.5, pose=HOME)
    assert policy.update(3, armed=True, present=False, loss=0.5) == 'l2'
    assert policy.start('l2') is None
    if end == 'disarm':
        policy.update(4, armed=False, present=False, loss=0.5)
    elif end in {'ps4_takeover', 'ps4_estop'}:
        policy.update(4, armed=True, present=False, loss=0.5, stop_reason=end)
        assert not policy.armed
        assert policy.reason == end
        assert policy.start('manual') == 'Drive is not armed'
    else:
        policy.finish(end)
        assert policy.update(20, armed=True, present=False, loss=0.5) is None
        policy.update(21, armed=True, present=True)
        policy.update(22, armed=True, present=True, loss=0.5)
        assert policy.update(25, armed=True, present=True, loss=0.5) == 'l2'
    assert not policy.returning
    assert policy.speed_limit == 100.0
    assert policy.take_goal() is None
