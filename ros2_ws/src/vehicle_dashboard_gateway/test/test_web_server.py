from __future__ import annotations

import asyncio
from concurrent.futures import Future
import os

import pytest


dispatched = []
snapshot_revision = 1


def _dispatch(command):
    dispatched.append(command)
    result = Future()
    result.set_result({})
    return result


def _snapshot():
    return {
        'mode': 'simulation',
        'valid': True,
        'stamp': 1,
        'map_revision': snapshot_revision,
        'map': {
            'width': 1,
            'height': 1,
            'resolution': 0.1,
            'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'data': (0,),
        },
    }


async def _exercise_server(aiohttp, server):
    global snapshot_revision
    base_url = 'http://127.0.0.1:8765'
    async with aiohttp.ClientSession() as session:
        response = await session.get(
            base_url + '/healthz',
            headers={'Host': 'attacker.example'},
        )
        assert response.status == 403

        with pytest.raises(aiohttp.WSServerHandshakeError) as invalid_origin:
            await session.ws_connect(
                base_url + '/ws',
                headers={'Origin': 'http://attacker.example:8765'},
            )
        assert invalid_origin.value.status == 403

        socket = await session.ws_connect(
            base_url + '/ws',
            headers={'Origin': base_url},
        )
        await socket.send_json({'type': 'soft_stop', 'requestId': 'stop-1'})
        await socket.receive()
        assert socket.close_code == 4401
        assert not server.has_clients

        socket = await session.ws_connect(
            base_url + '/ws',
            headers={'Origin': base_url},
        )
        await socket.send_json({'type': 'authenticate', 'token': 'test-token'})
        auth = await socket.receive_json()
        snapshot = await socket.receive_json()
        assert auth == {
            'type': 'ack',
            'requestId': 'authenticate',
            'ok': True,
        }
        assert snapshot['type'] == 'snapshot'
        assert snapshot['payload']['map']['data'] == [0]

        repeated = await asyncio.wait_for(socket.receive_json(), timeout=1.0)
        assert repeated['type'] == 'snapshot'
        assert 'map' not in repeated['payload']
        assert server.has_clients

        snapshot_revision += 1
        changed = await asyncio.wait_for(socket.receive_json(), timeout=1.0)
        assert changed['type'] == 'snapshot'
        assert changed['payload']['map']['data'] == [0]

        await socket.send_json({'type': 'soft_stop', 'requestId': 'stop-1'})
        async with asyncio.timeout(2.0):
            while True:
                message = await socket.receive_json()
                if message.get('requestId') == 'stop-1':
                    assert message == {
                        'type': 'ack',
                        'requestId': 'stop-1',
                        'ok': True,
                    }
                    break
        await socket.close()
        async with asyncio.timeout(1.0):
            while server.has_clients:
                await asyncio.sleep(0.02)


def test_server_enforces_host_origin_first_frame_auth_and_request_ack(monkeypatch):
    try:
        import aiohttp
    except ImportError:
        if os.name == 'nt':
            raise
        pytest.skip('python3-aiohttp must be installed by rosdep')
    from aiohttp import web as aiohttp_web
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    send_json = aiohttp_web.WebSocketResponse.send_json

    async def delayed_auth_ack(self, data, *args, **kwargs):
        if data.get('type') == 'ack' and data.get('requestId') == 'authenticate':
            await asyncio.sleep(0.3)
        return await send_json(self, data, *args, **kwargs)

    dispatched.clear()
    server = DashboardWebServer(
        token='test-token',
        static_directory='',
        dispatch=_dispatch,
        snapshot=_snapshot,
    )
    monkeypatch.setattr(
        aiohttp_web.WebSocketResponse,
        'send_json',
        delayed_auth_ack,
    )
    server.start()
    try:
        asyncio.run(_exercise_server(aiohttp, server))
    finally:
        server.stop()
    assert any(command['type'] == '_disconnect_stop' for command in dispatched)


def test_stop_is_dispatched_and_acked_while_map_save_is_pending():
    aiohttp = pytest.importorskip('aiohttp')
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    pending = Future()
    commands = []

    def dispatch(command):
        commands.append(command['type'])
        if command['type'] == 'save_map':
            return pending
        result = Future()
        result.set_result({})
        return result

    async def exercise():
        base_url = 'http://127.0.0.1:8765'
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(base_url + '/ws', headers={'Origin': base_url}) as ws:
                await ws.send_json({'type': 'authenticate', 'token': 'test-token'})
                assert (await ws.receive_json())['ok']
                await ws.send_json({'type': 'save_map', 'requestId': 'save'})
                await ws.send_json({'type': 'soft_stop', 'requestId': 'stop'})
                assert await ws.receive_json(timeout=1) == {
                    'type': 'ack', 'requestId': 'stop', 'ok': True,
                }
                assert commands == ['save_map', 'soft_stop']
                assert not pending.done()

    server = DashboardWebServer('test-token', '', dispatch, lambda: {'valid': False})
    server.start()
    try:
        asyncio.run(exercise())
    finally:
        server.stop()
