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

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def validator():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1] / 'scripts' / 'validate_twist_mux.py'
    spec = importlib.util.spec_from_file_location('validate_twist_mux', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ClockScenario:
    """Lease expiry observed at a configurable simulation/wall time ratio."""

    def __init__(self, module, monkeypatch, rate, sim_time=True, wall_timeout=30.0):
        self.wall = 0.0
        self.sim = 10.0
        self.rate = rate
        self.messages = []
        self.node = SimpleNamespace(
            use_mux_sim_time=sim_time,
            wall_timeout=wall_timeout,
            navigation_publisher=SimpleNamespace(publish=self.messages.append),
            teleop_publisher=SimpleNamespace(publish=self.messages.append),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
                nanoseconds=int(self.sim * 1e9)
            )),
            get_logger=lambda: SimpleNamespace(info=lambda _: None),
            _command=module.MuxAcceptance._command,
        )
        self.node._lease_time = lambda: module.MuxAcceptance._lease_time(self.node)
        monkeypatch.setattr(module.time, 'monotonic', lambda: self.wall)
        monkeypatch.setattr(module.rclpy, 'spin_once', self.spin_once)

    def spin_once(self, node, timeout_sec):
        self.wall += timeout_sec
        self.sim += timeout_sec * self.rate
        lease_elapsed = self.sim - 10.0 if node.use_mux_sim_time else self.wall
        node.last_output = node._command(0.12 if lease_elapsed >= 0.5 else 0.80)

    def handoff(self, module):
        module.MuxAcceptance.phase(self.node, 1.2, 0.12, None, 0.12, 'handoff')


def test_handoff_waits_for_simulated_lease_at_low_realtime_factor(validator, monkeypatch):
    scenario = ClockScenario(validator, monkeypatch, rate=0.1)
    scenario.handoff(validator)
    assert scenario.sim - 10.0 >= 1.2
    assert scenario.wall >= 12.0
    assert scenario.node.last_output.linear.x == pytest.approx(0.12)


def test_stopped_clock_fails_with_bounded_wall_timeout(validator, monkeypatch):
    scenario = ClockScenario(validator, monkeypatch, rate=0.0, wall_timeout=1.0)
    with pytest.raises(RuntimeError, match=r'wall timeout.*0.000s elapsed'):
        scenario.handoff(validator)
    assert scenario.wall <= 1.05


def test_clock_too_slow_still_has_wall_deadline(validator, monkeypatch):
    scenario = ClockScenario(validator, monkeypatch, rate=0.01, wall_timeout=1.0)
    with pytest.raises(RuntimeError, match='wall timeout'):
        scenario.handoff(validator)
    assert scenario.wall <= 1.05


def test_realtime_mux_does_not_wait_for_optional_simulation_clock(validator, monkeypatch):
    scenario = ClockScenario(validator, monkeypatch, rate=0.0, sim_time=False)
    scenario.handoff(validator)
    assert 1.2 <= scenario.wall <= 1.3
    assert scenario.sim == 10.0


@pytest.mark.parametrize('sim_time', [False, True])
def test_clock_selection_comes_from_mux_parameter(validator, sim_time):
    response = SimpleNamespace(values=[SimpleNamespace(
        type=validator.ParameterType.PARAMETER_BOOL,
        bool_value=sim_time,
    )])
    requests = []
    applied = []
    destroyed = []
    client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda request: (
            requests.append(request)
            or SimpleNamespace(done=lambda: True, result=lambda: response)
        ),
    )
    node = SimpleNamespace(
        create_client=lambda service, name: client,
        destroy_client=destroyed.append,
        set_parameters=lambda parameters: (
            applied.extend(parameters) or [SimpleNamespace(successful=True)]
        ),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)),
    )
    validator.MuxAcceptance.match_mux_clock(node)
    assert requests[0].names == ['use_sim_time']
    assert applied[0].name == 'use_sim_time'
    assert applied[0].value == sim_time
    assert node.use_mux_sim_time == sim_time
    assert destroyed == [client]
