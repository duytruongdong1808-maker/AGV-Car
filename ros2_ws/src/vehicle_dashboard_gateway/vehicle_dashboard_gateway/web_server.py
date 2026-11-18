"""Loopback HTTP/WebSocket transport for the dashboard gateway."""

from __future__ import annotations

import asyncio
from concurrent.futures import Future
import hmac
from pathlib import Path
import threading
from typing import Any, Callable

from aiohttp import web, WSMsgType

from .protocol import ack, MAX_MESSAGE_BYTES, ProtocolError, validate_authenticate
from .protocol import validate_command
from .security import ALLOWED_HOSTS, LOOPBACK_HOST, LOOPBACK_PORT
from .security import load_json_object, valid_origin


class DashboardWebServer:
    """
    Own an aiohttp event loop in a background thread.

    ROS work is handed to ``dispatch`` as a concurrent future, ensuring that
    the web thread never directly calls publishers, services, or actions.
    """

    def __init__(
        self,
        token: str,
        static_directory: str,
        dispatch: Callable[[dict[str, Any]], Future[dict[str, Any]]],
        snapshot: Callable[[], dict[str, Any]],
        extra_messages: Callable[[], list[dict[str, Any]]] = lambda: [],
    ) -> None:
        self.token = token
        # Sent every tick even without a valid map (e.g. LiDAR motor state:
        # the map cannot exist until the LiDAR has been started).
        self._extra_messages = extra_messages
        self.static_directory = (
            Path(static_directory).expanduser().resolve()
            if static_directory
            else None
        )
        self.dispatch = dispatch
        self.snapshot = snapshot
        self._loop: asyncio.AbstractEventLoop | None = None
        self._runner: web.AppRunner | None = None
        self._thread: threading.Thread | None = None
        self._started = threading.Event()
        self._start_error: BaseException | None = None
        self._clients: set[web.WebSocketResponse] = set()
        self._client_map_revisions: dict[web.WebSocketResponse, int] = {}
        self._connecting = False
        self._broadcast_task: asyncio.Task[None] | None = None

    @property
    def launch_url(self) -> str:
        return f'http://{LOOPBACK_HOST}:{LOOPBACK_PORT}/#token={self.token}'

    @web.middleware
    async def _host_guard(
        self,
        request: web.Request,
        handler: Callable[[web.Request], Any],
    ) -> web.StreamResponse:
        if request.headers.get('Host', '').lower() not in ALLOWED_HOSTS:
            raise web.HTTPForbidden(text='invalid Host header')
        return await handler(request)

    async def _health(self, _request: web.Request) -> web.Response:
        return web.json_response({'ok': True, 'service': 'vehicle_dashboard_gateway'})

    async def _static(self, request: web.Request) -> web.StreamResponse:
        if self.static_directory is None or not self.static_directory.is_dir():
            raise web.HTTPServiceUnavailable(
                text='dashboard static directory is not configured or does not exist'
            )
        relative = request.match_info.get('path', '') or 'index.html'
        candidate = (self.static_directory / relative).resolve()
        if not candidate.is_relative_to(self.static_directory):
            raise web.HTTPForbidden(text='invalid path')
        if candidate.is_dir():
            candidate = candidate / 'index.html'
        if not candidate.is_file():
            # A client-side route is served by the dashboard shell.
            candidate = self.static_directory / 'index.html'
        if not candidate.is_file():
            raise web.HTTPNotFound()
        return web.FileResponse(candidate)

    @property
    def has_clients(self) -> bool:
        """True while an authenticated dashboard is connected."""
        return bool(self._clients)

    async def _await_dispatch(self, command: dict[str, Any]) -> dict[str, Any]:
        saving_map = command['type'] == 'save_map'
        try:
            return await asyncio.wait_for(
                asyncio.wrap_future(self.dispatch(command)),
                timeout=15.0 if saving_map else 2.0,
            )
        except asyncio.TimeoutError:
            if saving_map:
                return {'error': 'map save timed out'}
            raise

    async def _websocket(self, request: web.Request) -> web.StreamResponse:
        if not valid_origin(request.headers.get('Origin')):
            raise web.HTTPForbidden(text='invalid Origin header')
        if self._clients or self._connecting:
            raise web.HTTPConflict(text='a dashboard client is already connected')
        self._connecting = True

        socket = web.WebSocketResponse(
            autoping=True,
            heartbeat=5.0,
            max_msg_size=MAX_MESSAGE_BYTES,
        )
        await socket.prepare(request)
        authenticated = False
        try:
            first = await asyncio.wait_for(socket.receive(), timeout=3.0)
            if first.type is not WSMsgType.TEXT:
                await socket.close(code=4401, message=b'authentication required')
                return socket
            try:
                supplied = validate_authenticate(load_json_object(first.data))
            except ProtocolError as exc:
                await socket.close(code=4401, message=str(exc).encode()[:120])
                return socket
            if not hmac.compare_digest(supplied, self.token):
                await socket.close(code=4401, message=b'invalid session token')
                return socket

            authenticated = True
            initial_snapshot = self.snapshot()
            await socket.send_json(ack('authenticate'))
            for extra in self._extra_messages():
                await socket.send_json(extra)
            if initial_snapshot.get('valid', True):
                await socket.send_json({'type': 'snapshot', 'payload': initial_snapshot})
                revision = initial_snapshot.get('map_revision')
                if isinstance(revision, int):
                    self._client_map_revisions[socket] = revision
            # Make the socket broadcast-eligible only after its initial full
            # snapshot is sent. Keep this registration block await-free.
            self._clients.add(socket)
            async for message in socket:
                if message.type is WSMsgType.TEXT:
                    request_id = 'invalid'
                    try:
                        parsed = load_json_object(message.data)
                        if isinstance(parsed.get('requestId'), str):
                            request_id = parsed['requestId'][:128]
                        command = validate_command(parsed)
                        result = await self._await_dispatch(command)
                        await socket.send_json(
                            ack(command['requestId'], error=result.get('error'))
                        )
                    except (ProtocolError, asyncio.TimeoutError) as exc:
                        await socket.send_json(ack(request_id, error=str(exc)))
                elif message.type in {WSMsgType.ERROR, WSMsgType.CLOSE, WSMsgType.CLOSED}:
                    break
        finally:
            self._connecting = False
            self._clients.discard(socket)
            self._client_map_revisions.pop(socket, None)
            if authenticated:
                # Fire-and-forget: the ROS watchdog also provides a deterministic
                # backstop if shutdown is already in progress.
                self.dispatch({'type': '_disconnect_stop', 'requestId': 'disconnect'})
        return socket

    async def _broadcast(self) -> None:
        while True:
            await asyncio.sleep(0.2)
            if not self._clients:
                continue
            for extra in self._extra_messages():
                for socket in tuple(self._clients):
                    try:
                        await socket.send_json(extra)
                    except (ConnectionError, RuntimeError):
                        self._clients.discard(socket)
            snapshot = self.snapshot()
            if not snapshot.get('valid', True):
                continue
            revision = snapshot.get('map_revision')
            for socket in tuple(self._clients):
                payload = snapshot
                if (
                    isinstance(revision, int)
                    and self._client_map_revisions.get(socket) == revision
                ):
                    payload = {
                        key: value for key, value in snapshot.items() if key != 'map'
                    }
                try:
                    await socket.send_json({'type': 'snapshot', 'payload': payload})
                    if isinstance(revision, int):
                        self._client_map_revisions[socket] = revision
                except (ConnectionError, RuntimeError):
                    self._clients.discard(socket)
                    self._client_map_revisions.pop(socket, None)

    async def _start(self) -> None:
        app = web.Application(middlewares=[self._host_guard], client_max_size=MAX_MESSAGE_BYTES)
        app.router.add_get('/healthz', self._health)
        app.router.add_get('/ws', self._websocket)
        app.router.add_get('/{path:.*}', self._static)
        self._runner = web.AppRunner(app, access_log=None)
        await self._runner.setup()
        site = web.TCPSite(self._runner, LOOPBACK_HOST, LOOPBACK_PORT)
        await site.start()
        self._broadcast_task = asyncio.create_task(self._broadcast())

    async def _cleanup(self) -> None:
        if self._broadcast_task is not None:
            self._broadcast_task.cancel()
            try:
                await self._broadcast_task
            except asyncio.CancelledError:
                pass
        for socket in tuple(self._clients):
            await socket.close(code=1001, message=b'gateway shutdown')
        if self._runner is not None:
            await self._runner.cleanup()

    def _thread_main(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._start())
        except BaseException as exc:  # surfaced synchronously by start()
            self._start_error = exc
            self._started.set()
            self._loop.close()
            return
        self._started.set()
        self._loop.run_forever()
        self._loop.run_until_complete(self._cleanup())
        self._loop.close()

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._thread_main,
            name='dashboard-web-server',
            daemon=True,
        )
        self._thread.start()
        if not self._started.wait(timeout=5.0):
            raise RuntimeError('dashboard web server did not start')
        if self._start_error is not None:
            raise RuntimeError('dashboard web server failed to start') from self._start_error

    def stop(self) -> None:
        if self._loop is not None and self._loop.is_running():
            self._loop.call_soon_threadsafe(self._loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=5.0)
