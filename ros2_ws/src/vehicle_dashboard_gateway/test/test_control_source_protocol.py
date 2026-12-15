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

import ast
from collections import deque
from concurrent.futures import Future
import json
import math
import secrets
from pathlib import Path
import sys
from threading import Lock
import time
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vehicle_dashboard_gateway.protocol import ProtocolError, validate_command
from vehicle_dashboard_gateway.drive_state import DriveStateCache
from vehicle_dashboard_gateway.mission_manager import MissionManager
from vehicle_dashboard_gateway.operator_session import OperatorSession
from vehicle_dashboard_gateway import safety


GATEWAY_SOURCE = (
    Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway' / 'gateway.py'
)


def unlinked_drive_sample():
    return {
        'linked': False, 'armed': None, 'motion_enabled': None, 'auto_locked': None,
        'boot_id': None, 'state_age_s': None,
    }


def stationary_hardware_sample():
    return {'age_s': 0.1, 'status': {
        'state': 'ready',
        'control': {
            'snapshot_stale': False, 'armed': False, 'motion_enabled': False,
            'auto_locked': False, 'ps4_active': False,
        },
        'command': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
        'motor_duty': [0.0] * 4,
        'odometry': {'valid': True, 'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
    }}


def gateway_method(name):
    tree = ast.parse(GATEWAY_SOURCE.read_text(encoding='utf-8'))
    gateway = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'DashboardGateway'
    )
    method = next(
        node for node in gateway.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    module = ast.Module(
        body=[ast.parse('from __future__ import annotations').body[0], method],
        type_ignores=[],
    )
    namespace = {'math': math, 'time': time, 'Future': Future, 'secrets': secrets,
                 'unlinked_drive_is_stationary': safety.unlinked_drive_is_stationary}
    exec(compile(ast.fix_missing_locations(module), str(GATEWAY_SOURCE), 'exec'), namespace)
    return namespace[name]


class ControlSourceCommandTest(unittest.TestCase):
    def test_live_profile_accepts_source_switch_only_with_operator_lease(self):
        sessions = OperatorSession()
        lease = sessions.claim('rviz-panel')['lease_id']
        dispatched = []
        node = SimpleNamespace(
            _operator_sessions=sessions,
            dispatch=lambda command: dispatched.append(command) or Future(),
        )
        submit = gateway_method('_submit_operator_command')
        command = {'type': 'set_control_source', 'source': 'rviz'}
        accepted, _, _ = submit(node, command, 'rviz-panel', 'invalid')
        self.assertFalse(accepted)
        accepted, reason, _ = submit(node, command, 'rviz-panel', lease)
        self.assertTrue(accepted, reason)
        self.assertEqual(dispatched, [dict(command, _source_operator=('rviz-panel', lease))])

    def test_source_switch_accepts_only_rviz_or_ps4(self):
        for source in ('rviz', 'ps4'):
            try:
                result = validate_command({
                    'type': 'set_control_source', 'requestId': 'source-1', 'source': source,
                })
            except ProtocolError as error:
                self.fail(f'valid source request was rejected: {error}')
            self.assertEqual(result['source'], source)
        with self.assertRaises(ProtocolError):
            validate_command({
                'type': 'set_control_source', 'requestId': 'source-2', 'source': 'auto',
            })

    def test_drive_state_cache_keeps_actual_source_and_ps4_availability(self):
        cache = DriveStateCache()
        sample = {
            'version': 3, 'linked': True, 'armed': False, 'motion_enabled': False,
            'auto_locked': False, 'lease_age_ms': 0, 'stop_reason': 'none',
            'rtt_ms_p95': None, 'loss': 0.0, 'state_age_s': 0.0, 'boot_id': 1,
            'control_source': 'ps4', 'ps4_receiver_ready': True,
            'ps4_connected': False, 'ps4_active': False,
        }

        self.assertTrue(cache.update(json.dumps(sample), 10.0))
        self.assertEqual(
            cache.message(10.0)['payload']['control_source'], 'ps4',
        )
        self.assertFalse(cache.update(json.dumps(dict(sample, control_source='auto')), 11.0))

    def test_lidar_stop_requires_fresh_stopped_non_auto_state(self):
        stop_error = getattr(safety, 'lidar_motor_stop_error', None)
        self.assertTrue(callable(stop_error), 'safe LiDAR stop policy is missing')
        drive = {
            'linked': True, 'armed': False, 'motion_enabled': False, 'ps4_active': False,
        }
        self.assertIsNone(stop_error(drive, 'manual', 'idle', 'idle'))
        self.assertTrue(stop_error(drive, 'auto', 'idle', 'idle'))
        self.assertTrue(stop_error(drive, 'manual', 'navigating', 'idle'))
        self.assertTrue(stop_error(
            dict(drive, armed=True), 'manual', 'idle', 'idle',
        ))
        self.assertTrue(stop_error(
            dict(drive, motion_enabled=True), 'manual', 'idle', 'idle',
        ))
        self.assertTrue(stop_error(
            dict(drive, ps4_active=True), 'manual', 'idle', 'idle',
        ))
        self.assertTrue(stop_error(None, 'manual', 'idle', 'idle'))

    def test_lidar_stop_uses_confirmed_idle_hardware_when_drive_never_linked(self):
        stop_error = safety.lidar_motor_stop_error
        drive = unlinked_drive_sample()
        hardware = stationary_hardware_sample()
        self.assertIsNone(stop_error(drive, 'manual', 'idle', 'idle', hardware))
        self.assertTrue(stop_error(drive, 'auto', 'idle', 'idle', hardware))
        self.assertTrue(stop_error(dict(drive, boot_id=7), 'manual', 'idle', 'idle', hardware))
        self.assertTrue(stop_error(drive, 'manual', 'idle', 'idle', dict(hardware, age_s=1.0)))
        hardware['status']['odometry']['vx'] = 0.1
        self.assertTrue(stop_error(drive, 'manual', 'idle', 'idle', hardware))
        hardware = stationary_hardware_sample()
        hardware['status']['control']['ps4_active'] = True
        self.assertTrue(stop_error(drive, 'manual', 'idle', 'idle', hardware))

    def test_handoff_completes_when_drive_never_linked_and_hardware_confirms_idle(self):
        advance = gateway_method('_advance_operator_release')
        advance.__globals__['unlinked_drive_is_stationary'] = getattr(
            safety, 'unlinked_drive_is_stationary', None,
        )
        sessions = OperatorSession()
        lease = sessions.claim('rviz', now=10.0)
        assert sessions.begin_release('rviz', lease['lease_id'], now=10.1)
        completion = Future()
        node = SimpleNamespace(
            _mode='robot', _operator_sessions=sessions,
            _operator_release_completion=completion, _operator_release_command_started=True,
            _operator_release_disarm_ok=None, _operator_release_disarm=None,
            _operator_release_retry_at=0.0,
            _drive_state=SimpleNamespace(message=lambda _: {'payload': unlinked_drive_sample()}),
            _hardware_status=SimpleNamespace(
                message=lambda _: {'payload': stationary_hardware_sample()}),
            _drive_control=SimpleNamespace(service_is_ready=lambda: False),
            _stop_needed=True, _navigation=SimpleNamespace(state='idle'),
            _goal_handle=None, _motion_pending=set(), _finish_operator_release=lambda _: None,
        )
        advance(node, 10.2)
        assert not completion.done()
        node._stop_needed = False
        advance(node, 10.3)
        assert completion.done() and completion.result() == {}
        assert sessions.claim('rviz', now=10.4)['granted']

    def test_expired_lease_mid_switch_uses_normal_stop_and_release_path(self):
        for stage in ('request_disarm', 'disarming', 'awaiting_stop', 'applying',
                      'awaiting_confirmation'):
            with self.subTest(stage=stage):
                clock = [10.0]
                with patch.object(time, 'monotonic', side_effect=lambda: clock[0]):
                    sessions = OperatorSession()
                    lease = sessions.claim('rviz')['lease_id']
                    switched, reply = Future(), Future()
                    events = []
                    node = SimpleNamespace(
                        _mode='robot', drive_mode='manual', _operator_sessions=sessions,
                        _source_switch=dict(stage=stage, completion=switched,
                                            service_future=reply,
                                            operator_binding=('rviz', lease)),
                        _lock=Lock(), _commands=deque(), _operator_release_queued=False,
                        _operator_release_completion=None, _operator_release_retry_at=0.0,
                        _operator_release_disarm=None,
                        _stop_needed=True, _last_seen={},
                        _navigation=SimpleNamespace(state='canceling'),
                        _goal_handle=object(), _motion_pending={object()},
                        _reset_drive_mode_if_needed=lambda _: None,
                        _record_nav_diagnostic=lambda *_, **__: None,
                        _flush_nav_diagnostics=lambda: None,
                        _request_navigation_stop=lambda: None,
                        _stop_robot_motion=lambda: events.append('stop'),
                        _invalidate_mission=lambda *_a, **_kw: events.append('invalidate'),
                        _teleop=SimpleNamespace(
                            poll=lambda *_: None,
                            watchdog=SimpleNamespace(stop=lambda **_: events.append('watchdog')),
                        ),
                        _velocity_publisher=SimpleNamespace(publish=events.append),
                        _twist=lambda velocity: velocity,
                        _drive_state=SimpleNamespace(
                            message=lambda _: {'payload': unlinked_drive_sample()},
                        ),
                        _drive_control=SimpleNamespace(service_is_ready=lambda: False),
                    )
                    hardware = stationary_hardware_sample()
                    node._hardware_status = SimpleNamespace(
                        message=lambda _: {'payload': hardware},
                    )
                    for name in (
                        '_queue_operator_release', '_control_tick', '_handle_command',
                        '_advance_operator_release', '_finish_operator_release',
                        '_supervise_control_source_switch', '_finish_control_source_switch',
                    ):
                        setattr(node, name, MethodType(gateway_method(name), node))
                    clock[0] = 12.0
                    assert sessions.expire() == 'rviz'
                    release = node._queue_operator_release()
                    node._control_tick()
                    assert node._source_switch is None and switched.result().get('error')
                    assert node._operator_release_command_started
                    assert events[:4] == ['invalidate', 'watchdog', (0.0, 0.0, 0.0), 'stop']
                    # A late reply cannot resurrect the source switch.
                    if not reply.done():
                        reply.set_result(SimpleNamespace(success=True))
                    node._advance_operator_release(clock[0])
                    assert not release.done() and not sessions.claim('next')['granted']
                    node._stop_needed = False
                    node._goal_handle = None
                    node._motion_pending.clear()
                    node._navigation.state = 'canceled'
                    hardware['status']['odometry']['vx'] = 0.1
                    node._advance_operator_release(clock[0])
                    assert not release.done() and not sessions.claim('next')['granted']
                    hardware['status']['odometry']['vx'] = 0.0
                    node._advance_operator_release(clock[0])
                    assert release.result() == {} and node._source_switch is None
                    assert sessions.claim('next')['granted']

    def test_source_switch_stops_before_canceling_and_disarming(self):
        calls = []
        mission = MissionManager()
        self.assertTrue(mission.start('goal', {'x': 1.0, 'y': 0.0, 'yaw': 0.0},
                                      source='navigation'))

        def cancel_mission(cause, **kwargs):
            mission.invalidate(cause, **kwargs)
            calls.append('cancel_mission')

        node = SimpleNamespace(
            _mode='robot',
            _source_switch=None,
            _last_source_switch_result={},
            _drive_state=SimpleNamespace(message=lambda _now: {'payload': {
                'linked': True, 'control_source': 'rviz',
                'ps4_receiver_ready': True, 'ps4_connected': True, 'ps4_active': False,
            }}),
            drive_mode='auto',
            _teleop=SimpleNamespace(watchdog=SimpleNamespace(
                stop=lambda **_: calls.append('stop_watchdog'),
            )),
            _velocity_publisher=SimpleNamespace(publish=lambda _msg: calls.append('stop_zero')),
            _twist=lambda vector: vector,
            _stop_robot_motion=lambda: calls.append('stop_movement'),
            _invalidate_mission=cancel_mission,
            _change_drive_mode=lambda _mode: calls.append('set_manual'),
        )

        response = gateway_method('_begin_control_source_switch')(
            node, {'source': 'ps4'}, Future(),
        )

        self.assertIsNone(response)
        self.assertEqual(mission.state, 'canceled')
        self.assertEqual(node._source_switch['target'], 'ps4')
        self.assertEqual(calls, [
            'stop_watchdog', 'stop_zero', 'stop_movement', 'cancel_mission',
            'set_manual',
        ])

    def test_source_switch_rejects_unavailable_ps4_telemetry(self):
        node = SimpleNamespace(
            _mode='robot',
            _source_switch=None,
            _drive_state=SimpleNamespace(message=lambda _now: {'payload': {
                'linked': True, 'control_source': 'rviz',
                'ps4_receiver_ready': None, 'ps4_connected': None, 'ps4_active': None,
            }}),
        )

        response = gateway_method('_begin_control_source_switch')(
            node, {'source': 'ps4'}, Future(),
        )

        self.assertEqual(
            response['error'], 'fresh firmware PS4 receiver and connection status is required',
        )

    def test_gateway_waits_for_disarm_and_neutral_ps4_before_authoritative_confirmation(self):
        for target in ('rviz', 'ps4'):
            with self.subTest(target=target):
                self._verify_source_confirmation(target)

    def test_source_switch_expired_lease_never_calls_firmware(self):
        completion = Future()
        node = SimpleNamespace(
            _source_switch={'target': 'ps4', 'completion': completion, 'stage': 'awaiting_stop',
                            'operator_binding': ('rviz', 'expired'), 'deadline': time.monotonic()+3},
            _operator_sessions=SimpleNamespace(authorize=lambda *_: False),
        )
        node._finish_control_source_switch = MethodType(
            gateway_method('_finish_control_source_switch'), node,
        )
        gateway_method('_supervise_control_source_switch')(node)
        self.assertIn('lease lost', completion.result()['error'])
        self.assertIsNone(node._source_switch)

    def test_generic_source_failure_never_retries(self):
        self._verify_source_confirmation('ps4', generic_failure=True)

    def _verify_source_confirmation(self, target, generic_failure=False):
        disarm_future = Future()
        source_future = Future()
        disarm_requests = []
        source_requests = []

        class Client:
            def __init__(self, requests, response):
                self.requests = requests
                self.response = response

            def service_is_ready(self):
                return True

            def call_async(self, request):
                self.requests.append(request)
                return self.response

        drive = {
            'linked': True, 'armed': True, 'motion_enabled': True,
            'ps4_active': True, 'control_source': 'rviz' if target == 'ps4' else 'ps4',
            'ps4_receiver_ready': True, 'ps4_connected': True,
            'stop_reason': 'none',
        }
        node = SimpleNamespace(
            _source_switch={
                'target': target, 'completion': Future(), 'stage': 'request_disarm',
                'deadline': time.monotonic() + 10.0, 'disarm_requested_at': None,
                'source_requested_at': None, 'service_future': None, 'reason': '',
            },
            _last_source_switch_result={'status': 'pending', 'reason': ''},
            _drive_control=Client(disarm_requests, disarm_future),
            _drive_source_control=Client(source_requests, source_future),
            _drive_state=SimpleNamespace(message=lambda _now: {'payload': drive}),
            _last_seen={'drive_state': time.monotonic()},
            _lock=Lock(), _stop_needed=False, _goal_handle=None, _motion_pending=set(),
            _navigation=SimpleNamespace(state='active'),
        )
        supervise = gateway_method('_supervise_control_source_switch')
        supervise.__globals__['SetBool'] = SimpleNamespace(
            Request=lambda data: SimpleNamespace(data=data),
        )
        node._finish_control_source_switch = MethodType(
            gateway_method('_finish_control_source_switch'), node,
        )

        supervise(node)
        self.assertFalse(disarm_requests[0].data)
        self.assertEqual(source_requests, [])
        disarm_future.set_result(SimpleNamespace(success=True, message=''))
        supervise(node)
        drive.update(armed=False, motion_enabled=False)
        node._last_seen['drive_state'] = time.monotonic()
        supervise(node)
        self.assertEqual(source_requests, [])
        drive['ps4_active'] = False
        node._last_seen['drive_state'] = time.monotonic()
        supervise(node)
        self.assertEqual(source_requests, [])
        node._navigation.state = 'idle'
        supervise(node)

        self.assertEqual(source_requests[0].data, target == 'ps4')
        deadline = node._source_switch['deadline']
        completion = node._source_switch['completion']
        message = 'firmware refused' if generic_failure else 'stop_burst_pending'
        source_future.set_result(SimpleNamespace(success=False, message=message))
        supervise(node)
        supervise(node)
        self.assertEqual(len(source_requests), 1)
        if generic_failure:
            self.assertEqual(completion.result(timeout=0), {'error': message})
            self.assertIsNone(node._source_switch)
            return
        self.assertFalse(completion.done())
        self.assertEqual(node._source_switch['deadline'], deadline)
        drive['ps4_active'] = True
        node._last_seen['drive_state'] = time.monotonic()
        supervise(node)
        self.assertEqual(len(source_requests), 1)
        drive['ps4_active'] = False
        node._last_seen['drive_state'] = time.monotonic()
        source_future = Future()
        node._drive_source_control.response = source_future
        supervise(node)
        self.assertEqual(len(source_requests), 2)
        self.assertEqual(source_requests[1].data, target == 'ps4')
        source_future.set_result(SimpleNamespace(success=True, message=''))
        supervise(node)
        self.assertFalse(node._source_switch['completion'].done())
        completion = node._source_switch['completion']
        drive['control_source'] = target
        supervise(node)
        self.assertFalse(completion.done())  # Matching but pre-request telemetry.
        node._last_seen['drive_state'] = node._source_switch['source_requested_at'] + 0.1
        supervise(node)
        self.assertEqual(node._last_source_switch_result['status'], 'confirmed')
        self.assertEqual(completion.result(), {})


if __name__ == '__main__':
    unittest.main()
