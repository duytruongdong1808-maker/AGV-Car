from __future__ import annotations

import asyncio
from concurrent.futures import Future
import os

import pytest


dispatched = []


def _dispatch(command):
    dispatched.append(command)
    result = Future()
    result.set_result({})
    return result


def _snapshot():
    return {'mode': 'simulation', 'stamp': 1}


async def _exercise_server(aiohttp):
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
        await socket.send_json({'type': 'soft_stop', 'requestId': 'stop-1'})
        assert await socket.receive_json() == {
            'type': 'ack',
            'requestId': 'stop-1',
            'ok': True,
        }
        await socket.close()


def test_server_enforces_host_origin_first_frame_auth_and_request_ack():
    try:
        import aiohttp
    except ImportError:
        if os.name == 'nt':
            raise
        pytest.skip('python3-aiohttp must be installed by rosdep')
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    dispatched.clear()
    server = DashboardWebServer(
        token='test-token',
        static_directory='',
        dispatch=_dispatch,
        snapshot=_snapshot,
    )
    server.start()
    try:
        asyncio.run(_exercise_server(aiohttp))
    finally:
        server.stop()
    assert any(command['type'] == '_disconnect_stop' for command in dispatched)
