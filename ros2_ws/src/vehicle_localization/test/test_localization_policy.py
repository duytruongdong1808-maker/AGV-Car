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

from importlib import util
from pathlib import Path

import pytest

SPEC = util.spec_from_file_location(
    'localization_policy', Path(__file__).resolve().parents[1] / 'scripts/localization_policy.py')
policy_module = util.module_from_spec(SPEC)
SPEC.loader.exec_module(policy_module)
LocalizationPolicy = policy_module.LocalizationPolicy


def cov(xy_var=0.01, yaw_var=0.01):
    values = [0.0] * 36
    values[0] = values[7] = xy_var
    values[35] = yaw_var
    return values


def test_confident_pose_never_trips():
    policy = LocalizationPolicy()
    assert not any(policy.update(t * 0.1, cov()) for t in range(50))
    assert not policy.lost


def test_uncertainty_must_persist_for_hold_time():
    policy = LocalizationPolicy(hold_s=1.0)
    assert not policy.update(0.0, cov(xy_var=0.2))  # std 0.63 m
    assert not policy.update(0.9, cov(xy_var=0.2))
    assert not policy.update(1.0, cov())             # recovered: timer reset
    assert not policy.update(1.5, cov(xy_var=0.2))
    assert policy.update(2.5, cov(xy_var=0.2))
    assert policy.lost
    assert not policy.update(3.0, cov(xy_var=0.2))   # only the transition reports


def test_yaw_uncertainty_alone_trips():
    policy = LocalizationPolicy()
    policy.update(0.0, cov(yaw_var=0.25))            # std 0.5 rad
    assert policy.update(1.0, cov(yaw_var=0.25))


def test_recovery_needs_margin_below_limit():
    policy = LocalizationPolicy()
    policy.update(0.0, cov(xy_var=0.2))
    policy.update(1.0, cov(xy_var=0.2))
    assert policy.lost
    policy.update(2.0, cov(xy_var=0.1))              # std 0.45 m: under the limit
    assert policy.lost                               # but above 0.35 m
    policy.update(3.0, cov(xy_var=0.04))             # std 0.28 m
    assert not policy.lost


@pytest.mark.parametrize('bad', [float('nan'), float('inf')])
def test_non_finite_covariance_counts_as_uncertain(bad):
    policy = LocalizationPolicy()
    policy.update(0.0, cov(xy_var=bad))
    assert policy.update(1.0, cov(xy_var=bad))


def test_initial_pose_grace_blocks_trip():
    policy = LocalizationPolicy()
    policy.on_initial_pose(0.0)
    assert not policy.update(0.5, cov(xy_var=0.25))
    assert not policy.update(5.0, cov(xy_var=0.25))
    assert not policy.lost


def test_grace_ends_after_timeout():
    policy = LocalizationPolicy()
    policy.on_initial_pose(0.0)
    assert not policy.update(10.5, cov(xy_var=0.25))
    assert policy.update(11.6, cov(xy_var=0.25))


def test_confident_pose_ends_grace_early():
    policy = LocalizationPolicy()
    policy.on_initial_pose(0.0)
    policy.update(1.0, cov(xy_var=0.1))
    assert not policy.update(2.0, cov(xy_var=0.25))
    assert policy.update(3.1, cov(xy_var=0.25))


def test_initial_pose_clears_lost():
    policy = LocalizationPolicy()
    policy.update(0.0, cov(xy_var=0.25))
    assert policy.update(1.0, cov(xy_var=0.25))
    assert policy.refuse_goals
    policy.on_initial_pose(2.0)
    assert not policy.lost
    assert not policy.refuse_goals
