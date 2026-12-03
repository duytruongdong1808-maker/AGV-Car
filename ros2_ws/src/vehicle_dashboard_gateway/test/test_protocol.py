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


def test_rviz_mapping_modes_and_guarded_mission_commands():
    for mode in ('advance', 'refresh'):
        command = {'type': 'start_mapping', 'requestId': 'map-1', 'mode': mode}
        assert validate_command(command) == command
    saved = dict(command, name='room.yaml', map_id='01234567-1234-1234-1234-123456789abc',
                 x=1.0, y=2.0, yaw=0.0)
    assert validate_command(saved) == saved
    with pytest.raises(ProtocolError):
        validate_command(dict(saved, mode='advance'))
    with pytest.raises(ProtocolError):
        validate_command(dict(saved, name='../room.yaml'))
    for kind in ('resume_mapping', 'stop_autonomy', 'remove_working_map',
                 'operator_return_home'):
        command = {'type': kind, 'requestId': 'map-1'}
        assert validate_command(command) == command
    goal = dict(command, type='operator_navigate_goal', x=1.0, y=0.0, yaw=0.0)
    assert validate_command(goal) == goal


def test_save_map_is_allowlisted():
    command = {'type': 'save_map', 'requestId': 'save-1'}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'filename': 'other'})


def test_map_load_accepts_a_filename_only():
    command = {'type': 'load_map', 'requestId': 'map-1', 'name': 'office.yaml'}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='name'):
        validate_command({'type': 'load_map', 'requestId': 'map-2', 'name': ''})
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'path': '/tmp/office.yaml'})


def test_extend_map_requires_a_filename_and_finite_map_pose():
    command = {
        'type': 'extend_map', 'requestId': 'extend-1', 'name': 'office.yaml',
        'map_id': '00000000-0000-0000-0000-000000000001',
        'x': 1.25, 'y': -2.0, 'yaw': 0.5,
    }
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='finite'):
        validate_command({**command, 'yaw': math.inf})
    with pytest.raises(ProtocolError, match='name'):
        validate_command({**command, 'name': '../office.yaml'})
    with pytest.raises(ProtocolError, match='map_id'):
        validate_command({**command, 'map_id': 'not-a-uuid'})
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'path': '/tmp/office.yaml'})


def test_initial_pose_requires_finite_pose_and_positive_finite_uncertainty():
    command = {
        'type': 'set_initial_pose', 'requestId': 'pose-1',
        'x': 1.0, 'y': -2.0, 'yaw': 0.5,
        'sigma_x': 0.2, 'sigma_y': 0.3, 'sigma_yaw': 0.1,
    }
    assert validate_command(command) == command
    for name, value in (
        ('sigma_x', 0), ('sigma_y', -1), ('sigma_yaw', 1e-300),
        ('yaw', math.inf),
    ):
        with pytest.raises(ProtocolError):
            validate_command({**command, name: value})


@pytest.mark.parametrize('kind', [
    'start_exploration', 'cancel_exploration', 'pause_exploration',
    'resume_exploration',
])
def test_exploration_commands_only_accept_request_envelope(kind):
    command = {'type': kind, 'requestId': 'explore-1'}
    assert validate_command(command) == command
    with pytest.raises(ProtocolError, match='unknown field'):
        validate_command({**command, 'behaviorTree': '/untrusted/tree.xml'})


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


@pytest.mark.parametrize('clearance', [0.40, 0.60])
def test_manual_clearance_protocol_accepts_bounded_meters(clearance):
    assert validate_command({
        'type': 'set_manual_clearance', 'requestId': 'clearance-1',
        'clearance_m': clearance,
    }) == {
        'type': 'set_manual_clearance', 'requestId': 'clearance-1',
        'clearance_m': clearance,
    }


@pytest.mark.parametrize(
    'clearance', [0.399, 0.601, True, float('nan'), float('inf'), 10 ** 1000],
)
def test_manual_clearance_protocol_rejects_invalid_or_weakening_values(clearance):
    with pytest.raises(ProtocolError):
        validate_command({
            'type': 'set_manual_clearance', 'requestId': 'clearance-2',
            'clearance_m': clearance,
        })


def test_runtime_map_mode_switch_accepts_explicit_mapping_or_localization_target():
    mapping = {
        'type': 'switch_map_mode', 'requestId': 'mode-map', 'mode': 'mapping',
    }
    localization = {
        'type': 'switch_map_mode', 'requestId': 'mode-loc', 'mode': 'localization',
        'name': 'office.yaml', 'map_id': '00000000-0000-0000-0000-000000000001',
        'x': 1.0, 'y': -2.0, 'yaw': 0.5,
    }

    assert validate_command(mapping) == mapping
    assert validate_command(localization) == localization


def test_runtime_localization_switch_rejects_invalid_map_pose_and_identity():
    command = {
        'type': 'switch_map_mode', 'requestId': 'mode-loc', 'mode': 'localization',
        'name': 'office.yaml', 'map_id': '00000000-0000-0000-0000-000000000001',
        'x': 1.0, 'y': -2.0, 'yaw': 0.5,
    }
    with pytest.raises(ProtocolError, match='name'):
        validate_command({**command, 'name': '../office.yaml'})
    with pytest.raises(ProtocolError, match='map_id'):
        validate_command({**command, 'map_id': 'stale'})
    with pytest.raises(ProtocolError, match='finite'):
        validate_command({**command, 'x': math.nan})
    with pytest.raises(ProtocolError, match='mode'):
        validate_command({**command, 'mode': 'automatic'})


def test_rviz_extra_lidar_buffer_uses_bounded_integer_centimeters():
    command = {'type': 'set_extra_buffer', 'requestId': 'buffer-1', 'enabled': True, 'cm': 0}
    assert validate_command(command) == command
    for invalid in (-1, 21, 1.5, True, '10'):
        with pytest.raises(ProtocolError):
            validate_command(dict(command, cm=invalid))
    with pytest.raises(ProtocolError):
        validate_command(dict(command, enabled='false'))
