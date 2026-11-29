"""Exercise concurrent command replies with an in-memory WebSocket session."""

import asyncio
from concurrent.futures import Future
import json

import pytest

from vehicle_dashboard_gateway.command_session import run_commands


@pytest.mark.parametrize('stop', ['soft_stop', 'drive_disarm'])
def test_stop_is_dispatched_and_acked_while_map_save_is_pending(stop):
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
        replies = asyncio.Queue()
        close = asyncio.Event()

        async def frames():
            yield json.dumps({'type': 'save_map', 'requestId': 'save'})
            yield json.dumps({'type': stop, 'requestId': 'stop'})
            await close.wait()

        session = asyncio.create_task(run_commands(frames(), dispatch, replies.put))
        try:
            assert await asyncio.wait_for(replies.get(), timeout=1) == {
                'type': 'ack', 'requestId': 'stop', 'ok': True,
            }
            assert commands == ['save_map', stop]
            assert not pending.done()
            pending.set_result({})
            assert await asyncio.wait_for(replies.get(), timeout=1) == {
                'type': 'ack', 'requestId': 'save', 'ok': True,
            }
        finally:
            close.set()
            await asyncio.wait_for(session, timeout=1)

    asyncio.run(exercise())


@pytest.mark.parametrize('kind', ['soft_stop', 'drive_disarm', 'release_operator'])
def test_disconnect_does_not_cancel_a_dispatched_stop(kind):
    pending = Future()

    async def frames():
        yield json.dumps({'type': kind, 'requestId': 'stop'})

    async def send(_):
        pytest.fail('a closed connection cannot receive an acknowledgment')

    asyncio.run(run_commands(frames(), lambda _: pending, send))
    assert not pending.done()


def test_invalid_command_does_not_close_the_session_before_stop():
    async def exercise():
        replies = asyncio.Queue()
        close = asyncio.Event()

        async def frames():
            yield '{"type":"lidar_motor","requestId":"bad","action":[]}'
            yield '{"type":"soft_stop","requestId":"stop"}'
            await close.wait()

        def dispatch(_):
            result = Future()
            result.set_result({})
            return result

        session = asyncio.create_task(run_commands(frames(), dispatch, replies.put))
        try:
            observed = {}
            for _ in range(2):
                reply = await asyncio.wait_for(replies.get(), timeout=1)
                observed[reply['requestId']] = reply['ok']
            assert observed == {'bad': False, 'stop': True}
        finally:
            close.set()
            await asyncio.wait_for(session, timeout=1)

    asyncio.run(exercise())
