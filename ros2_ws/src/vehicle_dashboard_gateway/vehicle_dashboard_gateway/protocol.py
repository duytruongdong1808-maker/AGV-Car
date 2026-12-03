"""Dependency-free validation for the dashboard wire protocol."""

from __future__ import annotations

import math
import re
from typing import Any
import uuid

from .transforms import clamp_teleop
from .manual_clearance import BASELINE_CLEARANCE_M, MAX_MANUAL_CLEARANCE_M


MAX_MESSAGE_BYTES = 65_536
REQUEST_ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}$')
RVIZ_MISSION_COMMANDS = frozenset({
    'start_mapping', 'resume_mapping', 'stop_autonomy', 'remove_working_map',
    'operator_navigate_goal', 'operator_return_home',
})


class ProtocolError(ValueError):
    """A client message does not conform to the allowlisted protocol."""


def _object(message: Any) -> dict[str, Any]:
    if not isinstance(message, dict):
        raise ProtocolError('message must be a JSON object')
    return message


def _exact_keys(message: dict[str, Any], required: set[str]) -> None:
    missing = required - message.keys()
    extra = message.keys() - required
    if missing:
        raise ProtocolError(f'missing field(s): {", ".join(sorted(missing))}')
    if extra:
        raise ProtocolError(f'unknown field(s): {", ".join(sorted(extra))}')


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ProtocolError(f'{name} must be a number')
    try:
        converted = float(value)
    except OverflowError as exc:
        raise ProtocolError(f'{name} must be finite') from exc
    if not math.isfinite(converted):
        raise ProtocolError(f'{name} must be finite')
    return converted


def _request_id(message: dict[str, Any]) -> str:
    value = message.get('requestId')
    if not isinstance(value, str) or not REQUEST_ID_PATTERN.fullmatch(value):
        raise ProtocolError('requestId has an invalid format')
    return value


def validate_command(message: Any) -> dict[str, Any]:
    """Validate and normalize one authenticated client command."""
    message = _object(message)
    kind = message.get('type')
    if not isinstance(kind, str):
        raise ProtocolError('type must be a string')
    request_id = _request_id(message)

    if kind in {
        'cancel_navigation', 'cancel_return_home', 'drive_arm', 'drive_disarm',
        'return_home', 'save_map', 'set_home', 'soft_stop',
        'claim_operator', 'release_operator',
        'start_exploration', 'cancel_exploration', 'pause_exploration',
        'resume_exploration', 'resume_mapping', 'stop_autonomy',
        'remove_working_map', 'operator_return_home',
    }:
        _exact_keys(message, {'type', 'requestId'})
        return {'type': kind, 'requestId': request_id}

    if kind == 'start_mapping':
        mode = message.get('mode')
        if mode not in ('refresh', 'advance'):
            raise ProtocolError('mapping mode must be refresh or advance')
        if mode == 'refresh' and 'name' in message:
            restore = {key: value for key, value in message.items() if key != 'mode'}
            return dict(validate_command(dict(restore, type='extend_map')), type=kind, mode=mode)
        _exact_keys(message, {'type', 'requestId', 'mode'})
        return {'type': kind, 'requestId': request_id, 'mode': mode}

    if kind == 'set_extra_buffer':
        _exact_keys(message, {'type', 'requestId', 'enabled', 'cm'})
        enabled, cm = message['enabled'], message['cm']
        if type(enabled) is not bool or type(cm) is not int or not 0 <= cm <= 20:
            raise ProtocolError('extra buffer requires boolean enabled and 0–20 integer cm')
        return {'type': kind, 'requestId': request_id, 'enabled': enabled, 'cm': cm}

    if kind == 'set_control_source':
        _exact_keys(message, {'type', 'requestId', 'source'})
        source = message['source']
        if not isinstance(source, str) or source not in {'rviz', 'ps4'}:
            raise ProtocolError('source must be rviz or ps4')
        return {'type': kind, 'requestId': request_id, 'source': source}

    if kind == 'set_manual_clearance':
        _exact_keys(message, {'type', 'requestId', 'clearance_m'})
        clearance = _finite(message['clearance_m'], 'clearance_m')
        if not BASELINE_CLEARANCE_M <= clearance <= MAX_MANUAL_CLEARANCE_M:
            raise ProtocolError('clearance_m must be between 0.40 and 0.60 m')
        return {'type': kind, 'requestId': request_id, 'clearance_m': clearance}

    if kind == 'load_map':
        _exact_keys(message, {'type', 'requestId', 'name'})
        name = message['name']
        if not isinstance(name, str) or not name or len(name) > 255:
            raise ProtocolError('name must be a map filename')
        return {'type': kind, 'requestId': request_id, 'name': name}

    if kind == 'switch_map_mode':
        mode = message.get('mode')
        if mode == 'mapping':
            _exact_keys(message, {'type', 'requestId', 'mode'})
            return {'type': kind, 'requestId': request_id, 'mode': mode}
        if mode != 'localization':
            raise ProtocolError('mode must be mapping or localization')
        _exact_keys(message, {
            'type', 'requestId', 'mode', 'name', 'map_id', 'x', 'y', 'yaw',
        })
        name = message['name']
        if (
            not isinstance(name, str)
            or not name
            or len(name) > 255
            or name != name.strip()
            or '/' in name
            or '\\' in name
            or not name.lower().endswith('.yaml')
        ):
            raise ProtocolError('name must be a map YAML filename')
        map_id = message['map_id']
        try:
            valid_map_id = map_id == '' or (
                isinstance(map_id, str) and str(uuid.UUID(map_id)) == map_id
            )
        except (ValueError, AttributeError):
            valid_map_id = False
        if not valid_map_id:
            raise ProtocolError('map_id must be empty or a canonical map UUID')
        values = {name: _finite(message[name], name) for name in ('x', 'y', 'yaw')}
        if not -math.pi <= values['yaw'] <= math.pi:
            raise ProtocolError('yaw must be within [-pi, pi]')
        return {
            'type': kind,
            'requestId': request_id,
            'mode': mode,
            'name': name,
            'map_id': map_id,
            **values,
        }

    if kind == 'preview_map':
        _exact_keys(message, {'type', 'requestId', 'name'})
        name = message['name']
        if (
            not isinstance(name, str)
            or not name
            or len(name) > 255
            or name != name.strip()
            or '/' in name
            or '\\' in name
            or not name.lower().endswith('.yaml')
        ):
            raise ProtocolError('name must be a map YAML filename')
        return {'type': kind, 'requestId': request_id, 'name': name}

    if kind == 'extend_map':
        _exact_keys(message, {
            'type', 'requestId', 'name', 'map_id', 'x', 'y', 'yaw',
        })
        name = message['name']
        if (
            not isinstance(name, str)
            or not name
            or len(name) > 255
            or name != name.strip()
            or '/' in name
            or '\\' in name
            or not name.lower().endswith('.yaml')
        ):
            raise ProtocolError('name must be a map YAML filename')
        map_id = message['map_id']
        try:
            valid_map_id = isinstance(map_id, str) and str(uuid.UUID(map_id)) == map_id
        except (ValueError, AttributeError):
            valid_map_id = False
        if not valid_map_id:
            raise ProtocolError('map_id must be a canonical map UUID')
        return {
            'type': kind,
            'requestId': request_id,
            'name': name,
            'map_id': map_id,
            'x': _finite(message['x'], 'x'),
            'y': _finite(message['y'], 'y'),
            'yaw': _finite(message['yaw'], 'yaw'),
        }

    if kind == 'set_initial_pose':
        names = ('x', 'y', 'yaw', 'sigma_x', 'sigma_y', 'sigma_yaw')
        _exact_keys(message, {'type', 'requestId', *names})
        values = {name: _finite(message[name], name) for name in names}
        for name in ('sigma_x', 'sigma_y', 'sigma_yaw'):
            variance = values[name] * values[name]
            if values[name] <= 0.0 or not math.isfinite(variance) or variance == 0.0:
                raise ProtocolError(
                    f'{name} must produce a positive finite covariance variance'
                )
        return {'type': kind, 'requestId': request_id, **values}

    if kind == 'set_drive_mode':
        _exact_keys(message, {'type', 'requestId', 'mode'})
        if not isinstance(message['mode'], str) or message['mode'] not in {'manual', 'auto'}:
            raise ProtocolError('mode must be manual or auto')
        return {'type': kind, 'requestId': request_id, 'mode': message['mode']}

    if kind == 'lidar_motor':
        _exact_keys(message, {'type', 'requestId', 'action'})
        if message['action'] not in {'start', 'stop'}:
            raise ProtocolError('action must be start or stop')
        return {'type': kind, 'requestId': request_id, 'action': message['action']}

    if kind in {'navigate_goal', 'operator_navigate_goal'}:
        _exact_keys(message, {'type', 'requestId', 'x', 'y', 'yaw'})
        return {
            'type': kind,
            'requestId': request_id,
            'x': _finite(message['x'], 'x'),
            'y': _finite(message['y'], 'y'),
            'yaw': _finite(message['yaw'], 'yaw'),
        }

    if kind == 'teleop_heartbeat':
        _exact_keys(
            message,
            {'type', 'requestId', 'vx', 'vy', 'wz', 'deadman'},
        )
        if not isinstance(message['deadman'], bool):
            raise ProtocolError('deadman must be a boolean')
        vx_raw = _finite(message['vx'], 'vx')
        vy_raw = _finite(message['vy'], 'vy')
        wz_raw = _finite(message['wz'], 'wz')
        vx, vy, wz = clamp_teleop(vx_raw, vy_raw, wz_raw)
        return {
            'type': kind,
            'requestId': request_id,
            'vx': vx,
            'vy': vy,
            'wz': wz,
            'deadman': message['deadman'],
        }

    raise ProtocolError(f'unsupported message type: {kind}')


def ack(request_id: str, *, error: str | None = None) -> dict[str, Any]:
    response: dict[str, Any] = {
        'type': 'ack',
        'requestId': request_id,
        'ok': error is None,
    }
    if error is not None:
        response['error'] = error
    return response
