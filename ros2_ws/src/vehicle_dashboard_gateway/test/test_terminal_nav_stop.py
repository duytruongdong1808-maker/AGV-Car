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

"""Exercise the real-profile stop callbacks without network or ROS I/O."""

import ast
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.mission_manager import MissionManager


MONITOR = SimpleNamespace(DO_NOTHING=0, STOP=1, SLOWDOWN=2, APPROACH=3, LIMIT=4)


def _callback(name):
    gateway = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'
    tree = ast.parse(gateway.read_text())
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = dict(time=time, math=math, json=json, CollisionMonitorState=MONITOR, String=object,
                     NAV2_LIFECYCLE_MAX_AGE_SECONDS=1.0,
                     GetState=SimpleNamespace(Request=object))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(gateway), 'exec'), namespace)
    return namespace[name]


@pytest.mark.parametrize('guard', ['collision_monitor', 'esp32'])
def test_obstacle_stop_is_terminal_from_either_guard(guard):
    """A clear sample before the next tick cannot make the stopped goal resume."""
    from threading import Lock

    mission = MissionManager()
    assert mission.start('one', {'x': 1.0, 'y': 0.0, 'yaw': 0.0}, source='navigation')
    cancel = []
    sample = {'boot_id': 1, 'stop_reason': 'proximity_stop'}
    node = SimpleNamespace(
        _mission=mission, _lock=Lock(), _last_seen={},
        _drive_boot_id=1,
        _drive_state=SimpleNamespace(
            update=lambda *_: True, message=lambda *_: {'payload': sample}, linked=True,
        ),
        _reset_drive_mode_if_needed=lambda *_: None,
        _record_nav_diagnostic=lambda *_args, **_kwargs: None,
        _request_mission_goal_cancel=lambda: cancel.append(True),
        _mission_readiness_error=lambda *_: pytest.fail('Terminal mission ticked for resume'),
    )
    node._invalidate_mission = _callback('_invalidate_mission').__get__(node)
    node._mission_safety_fault = _callback('_mission_safety_fault').__get__(node)
    if guard == 'esp32':
        drive = _callback('_on_drive_state')
        drive(node, SimpleNamespace(data='fixture'))
        sample['stop_reason'] = 'none'
        drive(node, SimpleNamespace(data='fixture'))
    else:
        collision = _callback('_on_collision_monitor_state')
        collision(node, SimpleNamespace(action_type=MONITOR.STOP, polygon_name='PolygonStop'))
        collision(node, SimpleNamespace(action_type=MONITOR.DO_NOTHING, polygon_name=''))
    assert mission.state == 'fault'
    assert cancel == [True]
    _callback('_mission_tick')(node)
    assert mission.state == 'fault'


@pytest.mark.parametrize('navigation_ready', [False, True])
def test_minimal_profile_polls_nav2_without_exploration(navigation_ready):
    calls = []
    client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda _: calls.append('bt_navigator') or object(),
    )
    absent = SimpleNamespace(service_is_ready=lambda: False)
    node = SimpleNamespace(
        _controllers=absent,
        _explore_enabled=False,
        _navigate=SimpleNamespace(server_is_ready=lambda: navigation_ready),
        _nav2_lifecycle_clients={'bt_navigator': client},
        _nav2_lifecycle_states={}, _nav2_lifecycle_updated_at={},
        _nav2_lifecycle_pending={}, _nav2_lifecycle_requested_at={},
    )
    _callback('_health_tick')(node)
    assert calls == (['bt_navigator'] if navigation_ready else [])


def test_real_profile_keeps_stale_supervisor_samples_unready(monkeypatch):
    nodes = ('planner_server', 'bt_navigator')
    clock = [10.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    node = SimpleNamespace(
        _supervisor_lifecycle_nodes=nodes, _supervisor_lifecycle=None,
        _nav2_lifecycle_clients={},
    )
    unavailable = _callback('_nav2_lifecycle_unready').__get__(node)
    receive = _callback('_on_supervisor_lifecycle_readiness').__get__(node)
    readiness = _callback('_start_readiness').__get__(node)
    sample = {'version': 1, 'checked_at': 10., 'start_blocker': '', 'execution_ready': True, 'nodes': {
        name: {'active': True, 'sampled_at_monotonic': 9.5} for name in nodes
    }}

    def feed(data):
        receive(SimpleNamespace(data=json.dumps(data)))

    assert unavailable(10.0) == list(nodes)
    feed(sample)
    assert unavailable(10.0) == []
    assert readiness(10.) == ('', True)
    assert readiness(11.1) == ('Supervisor readiness stale', False)
    sample['start_blocker'] = 'fresh hardware status'
    feed(sample)
    assert readiness(10.) == ('fresh hardware status', False)
    sample.pop('start_blocker')
    feed(sample)
    assert readiness(10.) == ('Supervisor readiness unavailable', False)
    sample.update(start_blocker='', execution_ready=False)
    feed(sample)
    assert readiness(10.) == ('', False)
    clock[0] = 10.6
    feed(sample)
    assert unavailable(10.6) == list(nodes)
    clock[0] = 11.0
    for state in sample['nodes'].values():
        state['sampled_at_monotonic'] = 10.9
    sample['nodes']['bt_navigator']['active'] = False
    feed(sample)
    assert unavailable(11.0) == ['bt_navigator']
    sample['nodes'].pop('planner_server')
    feed(sample)
    assert unavailable(11.0) == list(nodes)
