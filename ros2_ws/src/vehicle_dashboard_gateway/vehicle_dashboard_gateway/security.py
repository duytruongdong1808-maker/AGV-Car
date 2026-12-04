"""Strict JSON parsing for operator commands."""

from __future__ import annotations

import json
from typing import Any

from .protocol import MAX_MESSAGE_BYTES, ProtocolError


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
