"""Dispatch authenticated frames in order and acknowledge them independently."""

import asyncio
from concurrent.futures import Future
from typing import Any, AsyncIterable, Awaitable, Callable

from .protocol import ack, ProtocolError, validate_command
from .security import load_json_object


async def run_commands(
    frames: AsyncIterable[str],
    dispatch: Callable[[dict[str, Any]], Future],
    send: Callable[[dict[str, Any]], Awaitable[None]],
) -> None:
    """Receive frames while each ROS command has its own acknowledgment deadline."""
    async def reply(request_id, error=None, *, completion=None, kind=None):
        if completion is not None:
            try:
                timeout = 15.0 if kind in {
                    'save_map', 'load_map', 'release_operator',
                } else 2.0
                result = await asyncio.wait_for(completion, timeout)
                error = result.get('error')
            except asyncio.TimeoutError:
                error = (
                    f'{kind.replace("_", " ")} timed out'
                    if kind in {'save_map', 'load_map'} else 'command timed out'
                )
        try:
            await send(ack(request_id, error=error))
        except ConnectionError:
            pass

    replies: set[asyncio.Task] = set()
    try:
        async for frame in frames:
            request_id = 'invalid'
            try:
                parsed = load_json_object(frame)
                if isinstance(parsed.get('requestId'), str):
                    request_id = parsed['requestId'][:128]
                command = validate_command(parsed)
            except ProtocolError as exc:
                task = asyncio.create_task(reply(request_id, str(exc)))
            except (ValueError, TypeError, OverflowError, RecursionError):
                task = asyncio.create_task(reply(request_id, 'malformed command'))
            else:
                # Dispatch synchronously so even a buffered Stop followed by
                # disconnect reaches ROS, and ROS observes frame order.
                kind = command['type']
                result = asyncio.wrap_future(dispatch(command))
                if kind in {'soft_stop', 'drive_disarm', 'release_operator'}:
                    result = asyncio.shield(result)
                task = asyncio.create_task(
                    reply(command['requestId'], completion=result, kind=kind)
                )
                task.add_done_callback(lambda done, future=result: future.cancel())
            replies.add(task)
            task.add_done_callback(replies.discard)
    finally:
        for task in replies:
            task.cancel()
        await asyncio.gather(*replies, return_exceptions=True)
