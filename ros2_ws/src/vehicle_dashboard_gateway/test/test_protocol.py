from __future__ import annotations

import math

import pytest

from vehicle_dashboard_gateway.protocol import ack, ProtocolError
from vehicle_dashboard_gateway.protocol import validate_command


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, '0.2'])
def test_teleop_rejects_nonfinite_and_non_numeric_values(value):
    with pytest.raises(ProtocolError):
        validate_command({
            'type': 'teleop_heartbeat',
            'requestId': 'teleop-1',
            'vx': value,
            'vy': 0.0,
            'wz': 0.0,
            'deadman': True,
        })


@pytest.mark.parametrize('yaw_sign', [1.0, -1.0])
def test_teleop_is_clamped_to_dashboard_limits(yaw_sign):
    command = validate_command({
        'type': 'teleop_heartbeat',
        'requestId': 'teleop-1',
        'vx': 5.0,
        'vy': -5.0,
        'wz': yaw_sign * 5.0,
        'deadman': True,
    })
    assert (command['vx'], command['vy'], command['wz']) == (0.5, -0.4, yaw_sign * 1.2)


def test_commands_require_valid_request_id_and_exact_schema():
    with pytest.raises(ProtocolError, match='requestId'):
        validate_command({'type': 'soft_stop', 'requestId': 'contains space'})
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({'type': 'soft_stop', 'requestId': 'stop-1', 'vx': 0})


def test_navigation_goal_accepts_only_finite_pose():
    command = validate_command({
        'type': 'navigate_goal',
        'requestId': 'goal-1',
        'x': 1.25,
        'y': -2,
        'yaw': 0.5,
    })
    assert command == {
        'type': 'navigate_goal',
        'requestId': 'goal-1',
        'x': 1.25,
        'y': -2.0,
        'yaw': 0.5,
    }


def test_ack_correlates_success_and_error():
    assert ack('goal-1') == {'type': 'ack', 'requestId': 'goal-1', 'ok': True}
    assert ack('goal-1', error='unavailable') == {
        'type': 'ack',
        'requestId': 'goal-1',
        'ok': False,
        'error': 'unavailable',
    }


def test_lidar_motor_accepts_only_start_or_stop():
    assert validate_command(
        {'type': 'lidar_motor', 'requestId': 'l-1', 'action': 'start'}
    ) == {'type': 'lidar_motor', 'requestId': 'l-1', 'action': 'start'}
    for bad in (
        {'type': 'lidar_motor', 'requestId': 'l-2', 'action': 'spin'},
        {'type': 'lidar_motor', 'requestId': 'l-3'},
        {'type': 'lidar_motor', 'requestId': 'l-4', 'action': 'stop', 'duty': 1},
    ):
        with pytest.raises(ProtocolError):
            validate_command(bad)


@pytest.mark.parametrize('kind', ['drive_arm', 'drive_disarm'])
def test_drive_controls_are_allowlisted(kind):
    """Accept only the request envelope for each drive service."""
    command = {'type': kind, 'requestId': 'drive-1'}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'vx': 0})


@pytest.mark.parametrize('kind', ['claim_operator', 'release_operator'])
def test_operator_session_commands_accept_only_request_envelope(kind):
    command = {'type': kind, 'requestId': 'operator-1'}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'lease_id': 'client-supplied'})


@pytest.mark.parametrize('mode', ['manual', 'auto'])
def test_drive_mode_command_accepts_only_exact_schema(mode):
    command = {'type': 'set_drive_mode', 'requestId': 'mode-1', 'mode': mode}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'armed': True})


@pytest.mark.parametrize('mode', ['Auto', '', None, True, 1, [], {}])
def test_drive_mode_rejects_invalid_values(mode):
    with pytest.raises(ProtocolError, match='mode'):
        validate_command({'type': 'set_drive_mode', 'requestId': 'mode-1', 'mode': mode})


def test_drive_mode_requires_mode_and_request_id():
    for command in (
        {'type': 'set_drive_mode', 'requestId': 'mode-1'},
        {'type': 'set_drive_mode', 'mode': 'auto'},
    ):
        with pytest.raises(ProtocolError):
            validate_command(command)


def test_legacy_map_topology_switch_is_not_an_operator_command():
    with pytest.raises(ProtocolError):
        validate_command({'type': 'switch_map_mode', 'requestId': 'mode-map', 'mode': 'mapping'})


@pytest.mark.parametrize('kind,fields', [
    ('start_exploration', {}),
    ('pause_exploration', {}),
    ('resume_exploration', {}),
    ('cancel_exploration', {}),
    ('return_home', {}),
    ('cancel_return_home', {}),
    ('set_home', {}),
    ('save_map', {}),
    ('load_map', {'name': 'office.yaml'}),
    ('preview_map', {'name': 'office.yaml'}),
    ('extend_map', {
        'name': 'office.yaml', 'map_id': '00000000-0000-0000-0000-000000000001',
        'x': 1.0, 'y': 1.0, 'yaw': 0.0,
    }),
    ('set_initial_pose', {
        'x': 1.0, 'y': 1.0, 'yaw': 0.0, 'sigma_x': 0.1, 'sigma_y': 0.1, 'sigma_yaw': 0.1,
    }),
])
def test_operator_protocol_rejects_features_outside_mvp(kind, fields):
    with pytest.raises(ProtocolError, match='unsupported message type'):
        validate_command({'type': kind, 'requestId': 'retired-feature', **fields})
