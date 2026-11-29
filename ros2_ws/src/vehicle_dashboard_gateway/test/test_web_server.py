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
        connected = await socket.receive_json()
        snapshot = await socket.receive_json()
        assert connected == {
            'type': 'ack',
            'requestId': 'connect',
            'ok': True,
        }

        with pytest.raises(aiohttp.WSServerHandshakeError) as second_client:
            await session.ws_connect(base_url + '/ws', headers={'Origin': base_url})
        assert second_client.value.status == 409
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


def test_server_enforces_host_origin_single_client_and_request_ack(monkeypatch):
    try:
        import aiohttp
    except ImportError:
        if os.name == 'nt':
            raise
        pytest.skip('python3-aiohttp must be installed by rosdep')
    from aiohttp import web as aiohttp_web
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    send_json = aiohttp_web.WebSocketResponse.send_json

    async def delayed_connect_ack(self, data, *args, **kwargs):
        if data.get('type') == 'ack' and data.get('requestId') == 'connect':
            await asyncio.sleep(0.3)
        return await send_json(self, data, *args, **kwargs)

    dispatched.clear()
    server = DashboardWebServer(
        static_directory='',
        dispatch=_dispatch,
        snapshot=_snapshot,
    )
    monkeypatch.setattr(
        aiohttp_web.WebSocketResponse,
        'send_json',
        delayed_connect_ack,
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
                assert (await ws.receive_json())['ok']
                await ws.send_json({'type': 'save_map', 'requestId': 'save'})
                await ws.send_json({'type': 'soft_stop', 'requestId': 'stop'})
                assert await ws.receive_json(timeout=1) == {
                    'type': 'ack', 'requestId': 'stop', 'ok': True,
                }
                assert commands == ['save_map', 'soft_stop']
                assert not pending.done()

    server = DashboardWebServer('', dispatch, lambda: {'valid': False})
    server.start()
    try:
        asyncio.run(exercise())
    finally:
        server.stop()


def test_shared_operator_adapter_keeps_lease_server_side():
    aiohttp = pytest.importorskip('aiohttp')
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    events = []
    dispatched = []

    def connect(client_id):
        events.append(('connect', client_id))
        return 'server-only-lease'

    def renew(client_id, lease_id):
        events.append(('renew', client_id, lease_id))
        return True

    def disconnect(client_id, lease_id):
        events.append(('disconnect', client_id, lease_id))

    def session_dispatch(command, client_id, lease_id):
        dispatched.append((command['type'], client_id, lease_id))
        result = Future()
        result.set_result({})
        return result

    async def exercise():
        base_url = 'http://127.0.0.1:8765'
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(
                base_url + '/ws', headers={'Origin': base_url},
            ) as socket:
                assert (await socket.receive_json())['requestId'] == 'connect'
                owner = await socket.receive_json()
                assert owner['type'] == 'operator_session'
                assert owner['payload']['owns_control'] is True
                assert 'lease_id' not in owner['payload']
                await socket.receive_json()  # initial snapshot
                await socket.send_json({'type': 'soft_stop', 'requestId': 'stop'})
                async with asyncio.timeout(2.0):
                    while True:
                        message = await socket.receive_json()
                        if message.get('requestId') == 'stop':
                            assert message['ok']
                            break
                await asyncio.sleep(0.25)

    server = DashboardWebServer(
        '', _dispatch, _snapshot, connect_client=connect,
        renew_client=renew, disconnect_client=disconnect,
        session_dispatch=session_dispatch,
    )
    server.start()
    try:
        asyncio.run(exercise())
    finally:
        server.stop()

    client_id = events[0][1]
    assert client_id.startswith('dashboard:')
    assert dispatched == [('soft_stop', client_id, 'server-only-lease')]
    assert any(event[0] == 'renew' for event in events)
    assert events[-1] == ('disconnect', client_id, 'server-only-lease')


def test_read_only_dashboard_disconnect_does_not_stop_the_owner():
    aiohttp = pytest.importorskip('aiohttp')
    from vehicle_dashboard_gateway.web_server import DashboardWebServer

    dispatched.clear()
    current_snapshot = {
        'valid': False,
        'operator': {
            'owner_client_id': 'rviz:owner',
            'owner_present': True,
            'handoff_pending': False,
        },
        'map': {'data': [0]},
    }

    async def exercise():
        base_url = 'http://127.0.0.1:8765'
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(
                base_url + '/ws', headers={'Origin': base_url},
            ) as socket:
                await socket.receive_json()  # connect acknowledgment
                owner = await socket.receive_json()
                assert owner['type'] == 'operator_session'
                assert owner['payload']['owns_control'] is False
                state = await socket.receive_json()
                assert state['type'] == 'operator_state'
                assert state['payload']['operator'] == {
                    'owner_client_id': 'rviz:owner',
                    'owner_present': True,
                    'handoff_pending': False,
                }
                assert 'map' not in state['payload']
                current_snapshot['operator'] = {
                    'owner_client_id': 'rviz:owner',
                    'owner_present': False,
                    'handoff_pending': True,
                }
                handoff = await socket.receive_json(timeout=1.0)
                assert handoff['type'] == 'operator_state'
                assert handoff['payload']['operator']['handoff_pending'] is True
                assert 'map' not in handoff['payload']

    server = DashboardWebServer(
        '', _dispatch, lambda: current_snapshot,
        connect_client=lambda _client_id: '',
        session_dispatch=lambda _command, _client_id, _lease_id: _dispatch({}),
    )
    server.start()
    try:
        asyncio.run(exercise())
    finally:
        server.stop()
    assert dispatched == []
