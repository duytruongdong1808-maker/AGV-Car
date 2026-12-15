"""USB LiDAR actions need both a matching firmware ACK and fresh telemetry."""

import time

from vehicle_dashboard_gateway.usb_lidar import (
    UsbLidarOperation,
    bridge_event_is_fresh,
    validate_usb_lidar_event,
)


def result(request_id='rviz-lidar-1', *, phase='acknowledged', generation=8,
           accepted=True, reason_code=0):
    return {
        'version': 1,
        'kind': 'result',
        'request_id': request_id,
        'phase': phase,
        'generation': generation,
        'accepted': accepted,
        'reason_code': reason_code,
        'reason': 'none' if reason_code == 0 else 'firmware rejected request',
        'bridge_monotonic_ns': time.monotonic_ns(),
    }


def status(request_id='rviz-lidar-1', *, generation=8, owner=2,
           motor_state=2, flags=0x2F):
    owner = {0: 'none', 1: 'ps4', 2: 'usb', 3: 'wifi'}.get(owner, owner)
    motor_state = {0: 'stopped', 1: 'starting', 2: 'running', 3: 'fault'}.get(
        motor_state, motor_state,
    )
    return {
        'version': 1,
        'kind': 'status',
        'request_id': request_id,
        'generation': generation,
        'owner': owner,
        'motor_state': motor_state,
        'flags': flags,
        'target_millihz': 5500,
        'speed_millihz': 5500,
        'sample_us': 123,
        'reason_code': 0,
        'bridge_monotonic_ns': time.monotonic_ns(),
    }


def test_start_requires_ack_matching_running_telemetry_and_live_scan():
    operation = UsbLidarOperation('rviz-lidar-1', 'start', 7, started_at=10.0)
    assert operation.service_response(True, '') is None
    assert operation.on_result(result(phase='received', generation=7), now=10.1) is None
    assert operation.on_result(result(phase='queued', generation=7), now=10.2) is None
    assert operation.on_result(result(generation=8), now=10.3) is None

    assert operation.on_status(status(generation=7), scan_age_s=0.1, now=10.4) is None
    assert operation.on_status(status(), scan_age_s=2.0, now=10.5) is None
    assert operation.on_status(status(flags=0x0F), scan_age_s=0.1, now=10.6) is None
    completed = operation.on_status(status(), scan_age_s=0.1, now=10.7)
    assert completed['ok'] is True
    assert completed['phase'] == 'verified'


def test_wrong_request_result_and_telemetry_cannot_complete_operation():
    operation = UsbLidarOperation('rviz-lidar-1', 'start', 7, started_at=20.0)
    operation.service_response(True, '')
    assert operation.on_result(result('late-request', generation=8), now=20.1) is None
    operation.on_result(result(generation=8), now=20.2)
    assert operation.on_status(status('late-request'), scan_age_s=0.1, now=20.3) is None
    assert operation.on_status(status(generation=9), scan_age_s=0.1, now=20.4) is None
    assert not operation.done


def test_stop_requires_ack_and_fresh_stopped_telemetry():
    operation = UsbLidarOperation('rviz-lidar-stop', 'stop', 8, started_at=30.0)
    operation.service_response(True, '')
    operation.on_result(result('rviz-lidar-stop', generation=8), now=30.1)
    assert operation.on_status(
        status('rviz-lidar-stop', owner=0, motor_state=0, flags=0x23),
        scan_age_s=0.0, now=30.2,
    )['ok'] is True


def test_status_before_service_response_is_rechecked_without_using_stale_feedback():
    operation = UsbLidarOperation('callback-order', 'stop', 8, started_at=35.0)
    operation.on_result(result('callback-order', generation=8), now=35.1)
    operation.on_status(
        status('callback-order', owner=0, motor_state=0, flags=0x23),
        scan_age_s=0.0, now=35.2,
    )
    assert operation.service_response(True, '') is None
    completed = operation.recheck(35.3)
    assert completed['ok'] is True
    assert operation.recheck(35.6) is completed


def test_service_rejection_timeout_and_lease_release_fail_closed_without_retry():
    rejected = UsbLidarOperation('rejected', 'start', 1, started_at=40.0)
    assert rejected.service_response(False, 'bridge offline')['ok'] is False

    timed_out = UsbLidarOperation('timed-out', 'start', 1, started_at=50.0)
    timed_out.service_response(True, '')
    result = timed_out.expire(50.0 + timed_out.timeout_s + 0.01)
    assert result['ok'] is False
    assert 'timed out' in result['error']
    assert timed_out.done

    released = UsbLidarOperation('released', 'start', 1, started_at=70.0)
    released.service_response(True, '')
    result = released.cancel('operator lease was released')
    assert result['ok'] is False
    assert 'lease' in result['error']


def test_bridge_status_schema_rejects_partial_or_ambiguous_success():
    valid = status()
    assert validate_usb_lidar_event(valid)['kind'] == 'status'
    malformed = dict(valid, flags=True)
    try:
        validate_usb_lidar_event(malformed)
    except ValueError:
        pass
    else:
        raise AssertionError('boolean flags must not be treated as fresh telemetry')

    ack = result()
    assert validate_usb_lidar_event(ack)['phase'] == 'acknowledged'
    malformed_ack = dict(ack, reason='none', accepted=1)
    try:
        validate_usb_lidar_event(malformed_ack)
    except ValueError:
        pass
    else:
        raise AssertionError('integer acceptance must not count as a firmware ACK')


def test_bridge_event_timestamp_rejects_delayed_and_future_events():
    event = result()
    stamp = event['bridge_monotonic_ns']
    assert bridge_event_is_fresh(event, stamp)
    assert bridge_event_is_fresh(event, stamp + 250_000_000)
    assert not bridge_event_is_fresh(event, stamp + 250_000_001)
    assert not bridge_event_is_fresh(event, stamp - 1)
    malformed = dict(event, bridge_monotonic_ns=True)
    assert not bridge_event_is_fresh(malformed, stamp)


def test_lidar_command_remains_behind_the_exclusive_operator_lease():
    import ast
    from pathlib import Path
    from types import SimpleNamespace

    gateway_path = Path(__file__).resolve().parents[1] / 'vehicle_dashboard_gateway/gateway.py'
    tree = ast.parse(gateway_path.read_text())
    method = next(node for node in ast.walk(tree)
                  if isinstance(node, ast.FunctionDef)
                  and node.name == '_submit_operator_command')
    future_import = ast.parse('from __future__ import annotations').body[0]
    namespace = {}
    exec(compile(ast.Module(body=[future_import, method], type_ignores=[]),
                 str(gateway_path), 'exec'), namespace)
    sent = []
    sessions = SimpleNamespace(authorize=lambda *_: False, renew=lambda *_: False)
    gateway = SimpleNamespace(_operator_sessions=sessions, dispatch=sent.append)
    command = {'type': 'lidar_motor', 'requestId': 'lease-test', 'action': 'start'}
    accepted, reason, pending = namespace['_submit_operator_command'](
        gateway, command, 'rviz:one', 'stale-lease',
    )
    assert not accepted and 'lease' in reason
    assert pending is None
    assert sent == []
