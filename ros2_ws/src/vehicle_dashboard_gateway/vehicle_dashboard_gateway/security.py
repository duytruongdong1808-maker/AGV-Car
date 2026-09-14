"""Pure HTTP/WebSocket input checks used by the loopback server."""

from __future__ import annotations

import json
from typing import Any
from urllib.parse import urlsplit

from .protocol import MAX_MESSAGE_BYTES, ProtocolError


LOOPBACK_HOST = '127.0.0.1'
LOOPBACK_PORT = 8765
ALLOWED_HOSTS = {'127.0.0.1:8765', 'localhost:8765'}


def valid_origin(origin: str | None) -> bool:
    if not origin:
        return False
    try:
        parsed = urlsplit(origin)
        return (
            parsed.scheme == 'http'
            and parsed.hostname in {'127.0.0.1', 'localhost'}
            and parsed.port == LOOPBACK_PORT
            and not parsed.username
            and not parsed.password
        )
    except ValueError:
        return False


def load_json_object(raw: str) -> dict[str, Any]:
    if len(raw.encode('utf-8')) > MAX_MESSAGE_BYTES:
        raise ProtocolError('message is too large')

    def no_duplicates(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        result: dict[str, Any] = {}
        for key, value in pairs:
            if key in result:
                raise ProtocolError(f'duplicate field: {key}')
            result[key] = value
        return result

    try:
        value = json.loads(raw, object_pairs_hook=no_duplicates)
    except ProtocolError:
        raise
    except (json.JSONDecodeError, UnicodeError) as exc:
        raise ProtocolError('message must be valid JSON') from exc
    if not isinstance(value, dict):
        raise ProtocolError('message must be a JSON object')
    return value
