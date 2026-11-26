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

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest


SCRIPTS_DIR = Path(__file__).resolve().parents[1] / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from readiness_policy import SCAN_FRESHNESS_TIMEOUT_SECONDS, ScanFreshness  # noqa: E402


def observe_valid_scan(policy: ScanFreshness, received_at: float) -> bool:
    return policy.observe(
        received_at,
        [math.inf, 1.2, math.nan],
        -math.pi,
        math.pi,
        0.01,
        0.1,
        10.0,
    )


def test_scan_must_be_received_before_readiness_can_pass():
    policy = ScanFreshness()

    assert not policy.is_fresh(0.0)
    assert observe_valid_scan(policy, 10.0)
    assert policy.is_fresh(10.0)
    assert policy.is_fresh(10.0 + SCAN_FRESHNESS_TIMEOUT_SECONDS)
    assert not policy.is_fresh(10.0 + SCAN_FRESHNESS_TIMEOUT_SECONDS + 0.001)


def test_positive_infinity_is_a_valid_no_return_sample():
    policy = ScanFreshness()

    assert policy.observe(
        4.0,
        [math.inf, math.inf],
        -math.pi,
        math.pi,
        0.01,
        0.1,
        10.0,
    )
    assert policy.is_fresh(4.0)


@pytest.mark.parametrize(
    'scan',
    [
        ([], -1.0, 1.0, 0.1, 0.1, 10.0),
        ([math.nan, math.nan], -1.0, 1.0, 0.1, 0.1, 10.0),
        ([0.05, 12.0], -1.0, 1.0, 0.1, 0.1, 10.0),
        ([1.0], math.nan, 1.0, 0.1, 0.1, 10.0),
        ([1.0], -1.0, 1.0, 0.1, 2.0, 1.0),
    ],
)
def test_empty_or_unusable_scan_does_not_refresh_readiness(scan):
    policy = ScanFreshness()
    assert observe_valid_scan(policy, 1.0)

    ranges, angle_min, angle_max, angle_increment, range_min, range_max = scan
    assert not policy.observe(
        2.0,
        ranges,
        angle_min,
        angle_max,
        angle_increment,
        range_min,
        range_max,
    )
    assert policy.last_usable_scan_at == 1.0
    assert not policy.is_fresh(2.501)


@pytest.mark.parametrize('timeout', [0.0, -1.0, math.inf, math.nan, True])
def test_scan_freshness_rejects_invalid_timeout(timeout):
    with pytest.raises(ValueError, match='finite and positive'):
        ScanFreshness(timeout)


def _real_gate_fixture(mode, *, amcl_active=False, transforms=None):
    pytest.importorskip('rclpy')
    from readiness_gate import ReadinessGate

    now = time.monotonic()
    scan = ScanFreshness()
    observe_valid_scan(scan, now)
    transform_set = set(transforms or {
        ('base_footprint', 'lidar_link'),
        ('odom', 'base_footprint'),
        ('map', 'odom'),
    })
    published_initial_poses = []
    gate = SimpleNamespace(
        mode=mode,
        require_controllers=not mode.startswith('real_'),
        wait_for_initial_pose=mode == 'real_localization',
        controllers_active=False,
        scan_freshness=scan,
        map_received=True,
        amcl_active=amcl_active,
        initial_pose_published=published_initial_poses,
        _can_transform=lambda target, source: (target, source) in transform_set,
        _publish_initial_pose=lambda: published_initial_poses.append(True),
    )
    return ReadinessGate, gate, published_initial_poses


def test_real_mapping_gate_does_not_require_sim_controllers_or_base_link():
    readiness_gate, gate, _ = _real_gate_fixture('real_mapping')

    assert readiness_gate._missing_requirements(gate) == []


def test_real_localization_waits_for_operator_initial_pose():
    readiness_gate, gate, published = _real_gate_fixture(
        'real_localization', amcl_active=True,
        transforms={
            ('base_footprint', 'lidar_link'),
            ('odom', 'base_footprint'),
        },
    )

    assert readiness_gate._missing_requirements(gate) == ['TF map -> odom']
    assert published == []
