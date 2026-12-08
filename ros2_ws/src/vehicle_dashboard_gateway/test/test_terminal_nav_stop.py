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
    namespace = dict(time=time, math=math, CollisionMonitorState=MONITOR, String=object,
                     GetState=SimpleNamespace(Request=object))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(gateway), 'exec'), namespace)
    return namespace[name]


@pytest.mark.parametrize('guard', ['collision_monitor', 'esp32'])
def test_obstacle_stop_is_terminal_from_either_guard(guard):
    """A clear sample before the next tick cannot make the stopped goal resume."""
    from threading import Lock

    mission = MissionManager(clearance_dwell_s=1.0)
    assert mission.start('one', {'x': 1.0, 'y': 0.0, 'yaw': 0.0}, source='navigation')
    cancel = []
    sample = {'boot_id': 1, 'stop_reason': 'proximity_stop'}
    node = SimpleNamespace(
        _terminal_obstacle_stop=True, _mission=mission, _lock=Lock(), _last_seen={},
        _drive_boot_id=1, _scan_receipt=1,
        _drive_state=SimpleNamespace(
            update=lambda *_: True, message=lambda *_: {'payload': sample}, linked=True,
        ),
        _reset_drive_mode_if_needed=lambda *_: None,
        _record_nav_diagnostic=lambda *_args, **_kwargs: None,
        _request_mission_goal_cancel=lambda **kw: cancel.append(kw.get('force', False)),
        _resume_held_mission_goal=lambda: pytest.fail('Canceled goal was resubmitted'),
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
        _controllers=absent, _amcl_state=absent,
        _explore_enabled=False, _runtime_mode_enabled=False,
        _terminal_obstacle_stop=True,
        _navigate=SimpleNamespace(server_is_ready=lambda: navigation_ready),
        _nav2_lifecycle_clients={'bt_navigator': client},
        _nav2_lifecycle_states={}, _nav2_lifecycle_updated_at={},
        _nav2_lifecycle_pending={}, _nav2_lifecycle_requested_at={},
    )
    _callback('_health_tick')(node)
    assert calls == (['bt_navigator'] if navigation_ready else [])
