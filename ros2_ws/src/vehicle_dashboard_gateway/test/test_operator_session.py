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

from vehicle_dashboard_gateway.operator_session import OperatorSession


def test_operator_session_grants_one_exclusive_lease():
    sessions = OperatorSession(lease_timeout=1.0)

    first = sessions.claim('rviz:one', now=10.0)
    second = sessions.claim('dashboard:one', now=10.1)
    repeated_claim = sessions.claim('rviz:one', now=10.15)

    assert first['granted']
    assert first['lease_id']
    assert not second['granted']
    assert second['lease_id'] == ''
    assert not repeated_claim['granted']
    assert repeated_claim['lease_id'] == ''
    assert sessions.authorize('rviz:one', first['lease_id'], now=10.2)
    assert not sessions.authorize('dashboard:one', first['lease_id'], now=10.2)
    assert not sessions.authorize('rviz:one', 'wrong-token', now=10.2)


def test_explicit_release_blocks_claim_until_safety_finishes():
    sessions = OperatorSession(lease_timeout=1.0)
    owner = sessions.claim('rviz:one', now=10.0)

    assert sessions.begin_release('rviz:one', owner['lease_id'], now=10.1)
    assert not sessions.authorize('rviz:one', owner['lease_id'], now=10.2)
    assert not sessions.claim('dashboard:one', now=10.2)['granted']
    assert sessions.state(now=10.2)['handoff_pending']

    sessions.complete_release(safe=True)
    next_owner = sessions.claim('dashboard:one', now=10.3)
    assert next_owner['granted']
    assert sessions.authorize('dashboard:one', next_owner['lease_id'], now=10.4)


def test_failed_release_stays_fail_closed():
    sessions = OperatorSession(lease_timeout=1.0)
    owner = sessions.claim('rviz:one', now=10.0)

    assert sessions.begin_release('rviz:one', owner['lease_id'], now=10.1)
    sessions.complete_release(safe=False)

    assert sessions.state(now=10.2)['handoff_pending']
    assert not sessions.claim('dashboard:one', now=10.3)['granted']


def test_expired_owner_is_revoked_and_requires_safety_completion():
    sessions = OperatorSession(lease_timeout=1.0)
    owner = sessions.claim('rviz:one', now=10.0)
    assert sessions.renew('rviz:one', owner['lease_id'], now=10.8)
    assert not sessions.expire(now=11.7)
    assert sessions.expire(now=11.9) == 'rviz:one'
    assert not sessions.authorize('rviz:one', owner['lease_id'], now=11.9)
    assert not sessions.claim('dashboard:one', now=11.9)['granted']

    sessions.complete_release(safe=True)
    assert sessions.claim('dashboard:one', now=12.0)['granted']


def test_fixed_path_profile_rejects_out_of_scope_operator_commands():
    """Map commands use the lease while legacy motion commands remain disabled."""
    import ast
    from pathlib import Path
    from types import SimpleNamespace

    path = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'
    tree = ast.parse(path.read_text())
    node = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                and n.name == '_submit_operator_command')
    stmt = ast.parse('from __future__ import annotations').body[0]
    ns = {}
    exec(compile(ast.Module(body=[stmt, node], type_ignores=[]), str(path), 'exec'), ns)
    sent = []
    gateway = SimpleNamespace(
        _terminal_obstacle_stop=True,
        _operator_sessions=SimpleNamespace(authorize=lambda *_: True, renew=lambda *_: True),
        dispatch=sent.append,
    )
    submit = ns['_submit_operator_command']
    for command in ('return_home', 'start_exploration', 'load_map'):
        ok, reason, _ = submit(gateway, {'type': command}, 'operator', 'lease')
        assert not ok and 'not supported' in reason
    assert not sent
    for command in ('navigate_goal', 'soft_stop', 'teleop_heartbeat', 'drive_disarm',
                    'save_map', 'preview_map', 'remove_working_map', 'set_home', 'stage_home'):
        ok, _, _ = submit(gateway, {'type': command}, 'operator', 'lease')
        assert ok
    assert len(sent) == 9

    for source in ('ps4', 'rviz'):
        switch = {'type': 'set_control_source', 'source': source}
        assert submit(gateway, switch, 'operator', 'lease')[0]
        assert sent[-1] == switch

    gateway._operator_sessions.authorize = lambda *_: False
    ok, reason, _ = submit(gateway, switch, 'operator', 'invalid-lease')
    assert not ok and 'lease' in reason
    assert len(sent) == 11
