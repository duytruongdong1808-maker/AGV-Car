"""Start/stop the LiDAR motor through the local radar bridge's control API."""

from __future__ import annotations

import json
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, Request, build_opener


class LidarMotorLink:
    """Talks to the radar bridge on this machine; never to the robot directly.

    Reading /api/state refreshes the radar bridge's idle timer. The gateway
    polls during an operator session, a confirmed live PS4 handoff, or an
    armed return-home window. Otherwise an idle Wi-Fi run stops after four seconds.
    """

    def __init__(self, url: str, token: str, timeout_s: float = 1.0) -> None:
        parts = urlsplit(url)
        if parts.scheme != 'http' or parts.hostname not in {'127.0.0.1', 'localhost'}:
            raise ValueError('lidar_radar_url must be an http:// loopback URL')
        if not token:
            raise ValueError('a radar control token is required')
        self._base = f'http://{parts.hostname}:{parts.port or 80}'
        self._token = token
        self._timeout_s = timeout_s
        self._opener = build_opener(ProxyHandler({}))

    def _request(self, path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
        headers = {}
        data = None
        if body is not None:
            data = json.dumps(body).encode('utf-8')
            headers = {'Content-Type': 'application/json', 'X-Radar-Token': self._token}
        request = Request(self._base + path, data=data, headers=headers)
        try:
            with self._opener.open(request, timeout=self._timeout_s) as response:
                return json.loads(response.read(1_048_576))
        except HTTPError as error:
            try:
                message = json.loads(error.read(4096)).get('error')
            except ValueError:
                message = None
            raise RuntimeError(message or f'radar HTTP {error.code}') from error

    def state(self) -> dict[str, Any]:
        try:
            raw = self._request('/api/state')
        except (OSError, URLError, RuntimeError, ValueError) as error:
            return {'available': False, 'error': f'radar unavailable: {error}'}
        return {
            'available': True,
            'connected': bool(raw.get('connected')),
            'ready': bool(raw.get('ready')),
            'motor': str(raw.get('motor', 'STOP')),
            'controlSource': str(raw.get('control_source', 'none')),
            'pending': raw.get('command_pending'),
            'error': str(raw.get('command_error') or raw.get('error') or ''),
        }

    def command(self, action: str) -> str | None:
        """Send start/stop; returns an error message, or None on success."""
        if action not in {'start', 'stop'}:
            raise ValueError('action must be start or stop')
        try:
            body: dict[str, Any] = {'action': action}
            if action == 'start':
                body['expected_generation'] = self._request('/api/state')[
                    'command_generation']
            self._request('/api/command', body)
        except (OSError, URLError, RuntimeError, ValueError, KeyError) as error:
            return str(error) or 'radar command failed'
        return None
