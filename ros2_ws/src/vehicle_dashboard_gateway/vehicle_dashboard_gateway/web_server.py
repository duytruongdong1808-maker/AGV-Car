"""Loopback HTTP/WebSocket transport for the dashboard gateway."""

from __future__ import annotations

import asyncio
from concurrent.futures import Future
from pathlib import Path
import threading
from typing import Any, AsyncIterator, Callable
import uuid

from aiohttp import web, WSMsgType

from .command_session import run_commands
from .protocol import ack, MAX_MESSAGE_BYTES
from .security import ALLOWED_HOSTS, LOOPBACK_HOST, LOOPBACK_PORT
from .security import valid_origin


class DashboardWebServer:
    """
    Own an aiohttp event loop in a background thread.

    ROS work is handed to ``dispatch`` as a concurrent future, ensuring that
    the web thread never directly calls publishers, services, or actions.
    """

    def __init__(
        self,
        static_directory: str,
        dispatch: Callable[[dict[str, Any]], Future[dict[str, Any]]],
        snapshot: Callable[[], dict[str, Any]],
        extra_messages: Callable[[], list[dict[str, Any]]] = lambda: [],
        *,
        connect_client: Callable[[str], str] = lambda _client_id: '',
        renew_client: Callable[[str, str], bool] = lambda _client_id, _lease: False,
        disconnect_client: Callable[[str, str], None] = lambda _client_id, _lease: None,
        session_dispatch: Callable[
            [dict[str, Any], str, str], Future[dict[str, Any]]
        ] | None = None,
    ) -> None:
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
        self._connect_client = connect_client
        self._renew_client = renew_client
        self._disconnect_client = disconnect_client
        self._session_dispatch = session_dispatch
        self._loop: asyncio.AbstractEventLoop | None = None
        self._runner: web.AppRunner | None = None
        self._thread: threading.Thread | None = None
        self._started = threading.Event()
        self._start_error: BaseException | None = None
        self._clients: set[web.WebSocketResponse] = set()
        self._client_map_revisions: dict[web.WebSocketResponse, int] = {}
        self._client_ids: dict[web.WebSocketResponse, str] = {}
        self._client_leases: dict[web.WebSocketResponse, str] = {}
        self._client_lock = threading.Lock()
        self._connecting = False
        self._broadcast_task: asyncio.Task[None] | None = None

    @property
    def launch_url(self) -> str:
        return f'http://{LOOPBACK_HOST}:{LOOPBACK_PORT}/'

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
        """True while a dashboard is connected."""
        return bool(self._clients)

    @staticmethod
    async def _text_frames(socket: web.WebSocketResponse) -> AsyncIterator[str]:
        async for message in socket:
            if message.type is WSMsgType.TEXT:
                yield message.data
            elif message.type in {WSMsgType.ERROR, WSMsgType.CLOSE, WSMsgType.CLOSED}:
                break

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
        client_id = f'dashboard:{uuid.uuid4().hex}'
        lease_id = self._connect_client(client_id) or ''
        with self._client_lock:
            self._client_ids[socket] = client_id
            self._client_leases[socket] = lease_id
        try:
            initial_snapshot = self.snapshot()
            await socket.send_json(ack('connect'))
            if self._session_dispatch is not None:
                await socket.send_json({
                    'version': 1,
                    'type': 'operator_session',
                    'payload': {'client_id': client_id, 'owns_control': bool(lease_id)},
                })
                state_payload = dict(initial_snapshot)
                state_payload.pop('map', None)
                await socket.send_json({
                    'version': 1,
                    'type': 'operator_state',
                    'payload': state_payload,
                })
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

            def dispatch(command):
                if self._session_dispatch is None:
                    return self.dispatch(command)
                with self._client_lock:
                    client_lease = self._client_leases.get(socket, '')
                return self._session_dispatch(command, client_id, client_lease)

            await run_commands(self._text_frames(socket), dispatch, socket.send_json)
        finally:
            self._connecting = False
            self._clients.discard(socket)
            self._client_map_revisions.pop(socket, None)
            with self._client_lock:
                old_client_id = self._client_ids.pop(socket, client_id)
                old_lease_id = self._client_leases.pop(socket, '')
            if old_lease_id:
                self._disconnect_client(old_client_id, old_lease_id)
            elif self._session_dispatch is None:
                # Preserve the pre-lease transport behavior for standalone
                # WebServer users and tests without the shared API.
                self.dispatch({'type': '_disconnect_stop', 'requestId': 'disconnect'})
        return socket

    async def _broadcast(self) -> None:
        while True:
            await asyncio.sleep(0.2)
            for socket in tuple(self._clients):
                with self._client_lock:
                    client_id = self._client_ids.get(socket, '')
                    lease_id = self._client_leases.get(socket, '')
                if lease_id and not self._renew_client(client_id, lease_id):
                    self.update_operator_lease(client_id, '')
            if not self._clients:
                continue
            for extra in self._extra_messages():
                for socket in tuple(self._clients):
                    try:
                        await socket.send_json(extra)
                    except (ConnectionError, RuntimeError):
                        self._clients.discard(socket)
            snapshot = self.snapshot()
            if self._session_dispatch is not None:
                state_payload = dict(snapshot)
                state_payload.pop('map', None)
                state_message = {
                    'version': 1,
                    'type': 'operator_state',
                    'payload': state_payload,
                }
                for socket in tuple(self._clients):
                    try:
                        await socket.send_json(state_message)
                    except (ConnectionError, RuntimeError):
                        self._clients.discard(socket)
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

    def update_operator_lease(self, client_id: str, lease_id: str) -> None:
        """Update the server-held credential without exposing it to the browser."""
        with self._client_lock:
            for socket, current_id in self._client_ids.items():
                if current_id == client_id:
                    self._client_leases[socket] = lease_id
                    return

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
