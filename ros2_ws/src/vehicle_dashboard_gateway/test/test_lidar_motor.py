from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading

import pytest

from vehicle_dashboard_gateway.lidar_motor import LidarMotorLink


class FakeRadar:
    """Mimics the radar bridge's /api/state and token-checked /api/command."""

    def __init__(self, token='radar-token'):
        self.token = token
        self.state = {
            'connected': True, 'ready': True, 'motor': 'STOP',
            'control_source': 'none', 'command_generation': 7,
            'command_pending': None, 'command_error': '', 'error': '',
            'points': [[0, 1000, 0]],
        }
        self.gets = 0
        self.commands = []
        radar = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                return

            def _send(self, code, body):
                data = json.dumps(body).encode()
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                assert self.path == '/api/state'
                radar.gets += 1
                self._send(200, radar.state)

            def do_POST(self):
                if self.headers.get('X-Radar-Token') != radar.token:
                    self._send(403, {'error': 'Invalid control request.'})
                    return
                body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                radar.commands.append(body)
                if body.get('action') == 'start' and body.get(
                        'expected_generation') != radar.state['command_generation']:
                    self._send(400, {'error': 'LiDAR state has changed.'})
                    return
                self._send(200, {'ok': True})

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.url = f'http://127.0.0.1:{self.server.server_port}/'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def radar():
    fake = FakeRadar()
    yield fake
    fake.close()


def test_state_is_a_small_allowlisted_summary(radar):
    state = LidarMotorLink(radar.url, 'radar-token').state()
    assert state == {
        'available': True, 'connected': True, 'ready': True, 'motor': 'STOP',
        'controlSource': 'none', 'pending': None, 'error': '',
    }
    assert radar.gets == 1


def test_start_uses_the_current_generation_and_the_token(radar):
    assert LidarMotorLink(radar.url, 'radar-token').command('start') is None
    assert radar.commands == [{'action': 'start', 'expected_generation': 7}]


def test_stop_needs_no_generation(radar):
    assert LidarMotorLink(radar.url, 'radar-token').command('stop') is None
    assert radar.commands == [{'action': 'stop'}]


def test_radar_errors_are_returned_not_raised(radar):
    assert LidarMotorLink(radar.url, 'wrong').command('stop') == 'Invalid control request.'
    radar.state['command_generation'] = 8
    link = LidarMotorLink(radar.url, 'radar-token')
    radar.state['command_generation'] = 9
    assert link.command('start') is None  # reads the generation just before POST


def test_unreachable_radar_reports_unavailable():
    link = LidarMotorLink('http://127.0.0.1:9/', 'radar-token', timeout_s=0.3)
    state = link.state()
    assert state['available'] is False and state['error']
    assert link.command('stop')


def test_rejects_non_loopback_urls_and_unknown_actions(radar):
    with pytest.raises(ValueError):
        LidarMotorLink('http://192.168.1.5:8768/', 'radar-token')
    with pytest.raises(ValueError):
        LidarMotorLink(radar.url, 'radar-token').command('spin')
