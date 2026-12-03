# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Manage the robot drive session over a nonblocking UDP socket."""

from collections import deque
import math
import secrets
import socket
from statistics import median
import time

from .drive_link import (
    BUFFER, COMMAND, MAX_BUFFER_CM, MAX_DATAGRAM, NONCE_SIZE, SOURCE, STATE, WELCOME,
    ControlSource, Kind, State,
    decode, encode,
)


PERIOD = 0.05
STATE_TIMEOUT = 1.0
COMMAND_TIMEOUT = 0.25
METRICS_WINDOW = 3.0
ZERO = COMMAND.pack(0.0, 0.0, 0.0, 0)
STOP_REASONS = (
    'none', 'boot', 'not_armed', 'lease_stop', 'lease_disarm', 'ps4_takeover',
    'operator_stop', 'session_replaced', 'interlock', 'invalid_command', 'ps4_estop',
    'odom_fault', 'battery_low', 'proximity_stop', 'control_source_changed',
    'control_source_rejected',
)


class DriveSession:
    """Exchange commands and feedback with a single drive-link peer."""

    def __init__(self, secret: bytes | None, peer: tuple[str, int], clock=time.monotonic) -> None:
        """Initialize a session which connects on its first tick if a secret is loaded."""
        self._secret = secret
        self._peer = peer
        self._clock = clock
        self._socket: socket.socket | None = None
        self._nonce = b''
        self._deadline = -math.inf
        self._boot_id: int | None = None
        self._state_at: float | None = None
        self._started_at: float | None = None
        self._received: deque[float] = deque()
        self._reset_session()

    def _reset_session(self) -> None:
        self._session_id = 0
        self._incoming_seq = self._outgoing_seq = 1
        self._lease_s = 0.0
        self._state: State | None = None
        self._command = ZERO
        self._auto = False
        self._odom_required = False
        self._command_at = -math.inf
        self._sent: dict[int, float] = {}
        self._rtts: deque[tuple[float, float]] = deque()
        self._arm_until = -math.inf
        self._prime_seq = 0
        self._stopping = False
        self._stop_retries = 0
        self._buffer_sample: tuple[float, bool, int] | None = None

    def _hello(self, now: float) -> None:
        self._reset_session()
        self._deadline = now + STATE_TIMEOUT
        self._nonce = secrets.token_bytes(NONCE_SIZE)
        if self._socket is None:
            connection = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                connection.setblocking(False)
                connection.connect(self._peer)
            except OSError:
                connection.close()
                return
            self._socket = connection
        self._send(Kind.HELLO, self._nonce)

    def _send(self, kind: Kind, payload: bytes = b'') -> int:
        assert self._socket is not None and self._secret is not None
        if kind not in (Kind.HELLO, Kind.JOIN):
            self._outgoing_seq += 1
        seq = self._outgoing_seq
        try:
            self._socket.send(encode(self._secret, kind, self._session_id, seq, payload))
        except OSError:
            return 0
        return seq

    def _receive(self, data: bytes, now: float) -> State | None:
        assert self._secret is not None
        try:
            if self._session_id:
                packet = decode(
                    self._secret, data, session_id=self._session_id, after_seq=self._incoming_seq,
                )
            else:
                packet = decode(self._secret, data)
        except ValueError:
            return None
        if not self._session_id:
            if packet.kind == Kind.CHALLENGE and not packet.session_id and packet.seq == 1:
                # The robot only opens a session for a JOIN that returns its
                # fresh nonce, so a replayed HELLO cannot take the link over.
                if packet.payload[:NONCE_SIZE] == self._nonce:
                    self._send(Kind.JOIN, packet.payload)
                return None
            if packet.kind != Kind.WELCOME or not packet.session_id or packet.seq != 1:
                return None
            nonce, boot_id, _, _, lease_stop_ms, _ = WELCOME.unpack(packet.payload)
            if nonce == self._nonce:
                self._session_id = packet.session_id
                self._boot_id = boot_id
                self._lease_s = lease_stop_ms / 1000
                self._deadline = now + STATE_TIMEOUT
                if self._started_at is None:
                    self._started_at = now
            return None
        if packet.kind == Kind.BUFFER_STATE:
            self._incoming_seq = packet.seq
            enabled, cm = BUFFER.unpack(packet.payload)
            if enabled in (0, 1) and cm <= MAX_BUFFER_CM:
                self._buffer_sample = (now, bool(enabled), cm)
            else:
                self._buffer_sample = None
            return None
        if packet.kind != Kind.STATE:
            return None
        self._incoming_seq = packet.seq
        sample = State(*STATE.unpack(packet.payload))
        if sample.boot_id != self._boot_id:
            self._boot_id = sample.boot_id
            self._buffer_sample = None
            self._auto = False
            self._command_at = -math.inf
            self._sent.clear()
            self._rtts.clear()
            self._arm_until = -math.inf
        self._state = sample
        self._state_at = now
        self._deadline = now + STATE_TIMEOUT
        self._received.append(now)
        sent_at = self._sent.pop(sample.last_cmd_seq, None)
        if sent_at is not None and now - sent_at <= METRICS_WINDOW:
            self._rtts.append((now, (now - sent_at) * 1000))
            if self._prime_seq and sample.last_cmd_seq >= self._prime_seq and (
                now < self._arm_until and now - sent_at < self._lease_s and not sample.armed
            ):
                if self._send(Kind.ARM):
                    self._arm_until = -math.inf
        if sample.armed:
            self._arm_until = -math.inf
        else:
            self._auto = False
            self._command_at = -math.inf
            self._stopping = False
        return sample

    def set_command(self, vx: float, vy: float, wz: float) -> None:
        """Remember a ROS command during an active armed session."""
        if self._state is None or not self._state.armed or self._stopping:
            return
        self._command = ZERO
        if all(math.isfinite(value) for value in (vx, vy, wz)):
            try:
                self._command = COMMAND.pack(vx, vy, wz, 0)
            except OverflowError:
                pass
        self._command_at = self._clock()

    def set_auto(self, requested: bool) -> None:
        """Remember the requested mode; every CMD also checks the live armed link."""
        self._auto = requested

    def set_odom_required(self, required: bool) -> None:
        """Ask the firmware to stop if odometry fails while ROS drives on its own.

        Return home runs in Manual mode (PS4 may still take over), so it cannot
        use the Auto flag. Flag bit 1 makes the firmware apply the same IMU and
        odometry check without locking the PS4 out.
        """
        self._odom_required = bool(required)

    def set_control_source(self, source: str) -> bool:
        """Request a firmware source change only from a fresh disarmed state."""
        if source not in {'rviz', 'ps4'}:
            return False
        now = self._clock()
        state = self._state if now < self._deadline else None
        if (
            state is None or state.armed or self._stopping or self._stop_retries
            or now < self._arm_until or self._socket is None
        ):
            return False
        requested = ControlSource.PS4 if source == 'ps4' else ControlSource.RVIZ
        if state.ps4_selected == (requested == ControlSource.PS4):
            return True
        self._command = ZERO
        self._auto = False
        self._odom_required = False
        return bool(self._send(Kind.SET_SOURCE, SOURCE.pack(requested)))

    def arm(self) -> bool:
        """Start priming the firmware for ARM with zero CMD keepalives."""
        now = self._clock()
        if self._state is None or now >= self._deadline or self._stopping or self._stop_retries:
            return False
        if not self._state.armed and now >= self._arm_until:
            self._arm_until = now + STATE_TIMEOUT
            self._prime_seq = 0
        return True

    def disarm(self) -> bool:
        """Stop command forwarding immediately and begin a four-packet STOP burst."""
        self._auto = False
        if not self._session_id:
            return False
        self._command_at = -math.inf
        self._arm_until = -math.inf
        self._stopping = True
        self._stop_retries = 3
        return bool(self._send(Kind.STOP))

    def extra_buffer_status(self) -> dict | None:
        """Return only a fresh confirmed configuration from the firmware."""
        now = self._clock()
        if self._buffer_sample is None or self._state is None or now >= self._deadline:
            return None
        at, enabled, cm = self._buffer_sample
        return {'enabled': enabled, 'cm': cm} if now - at <= 0.75 else None

    def request_extra_buffer_status(self) -> bool:
        """Poll optional status; an older firmware need not understand the request."""
        return (
            bool(self._session_id) and self._state is not None
            and self._clock() < self._deadline and bool(self._send(Kind.GET_BUFFER))
        )

    def set_extra_buffer(self, enabled: bool, cm: int) -> bool:
        """Send configuration without changing or arming motion commands."""
        if (type(enabled) is not bool or type(cm) is not int or not 0 <= cm <= MAX_BUFFER_CM
                or self.extra_buffer_status() is None or self._state is None
                or self._state.armed or self._state.motion_enabled or self._stopping
                or self._clock() < self._arm_until):
            return False
        return bool(self._send(Kind.SET_BUFFER, BUFFER.pack(enabled, cm)))

    def tick(self) -> State | None:
        """Receive new feedback, send the next keepalive, and return new valid odometry."""
        if self._secret is None:
            return None
        now = self._clock()
        if now >= self._deadline:
            self._hello(now)
        if self._socket is None:
            return None
        latest = None
        for _ in range(64):
            try:
                data = self._socket.recv(MAX_DATAGRAM + 1)
            except OSError:
                break
            sample = self._receive(data, now)
            if sample is not None:
                latest = sample

        self._sent = {
            seq: sent for seq, sent in self._sent.items() if now - sent <= METRICS_WINDOW
        }
        if self._stop_retries:
            self._stop_retries -= 1
            self._send(Kind.STOP)
        elif not self._stopping and self._state is not None:
            if self._state.armed:
                command = self._command if now - self._command_at <= COMMAND_TIMEOUT else ZERO
                self._send_command(command, now)
            elif now < self._arm_until:
                seq = self._send_command(ZERO, now)
                self._prime_seq = self._prime_seq or seq

        if latest is not None and latest.odom_valid and all(
            math.isfinite(value) for value in latest[6:12]
        ):
            # STATE supplies an absolute pose in the current boot's odom frame.
            return latest
        return None

    def _send_command(self, command: bytes, now: float) -> int:
        auto = (self._auto and self._state is not None and self._state.armed
                and now < self._deadline and not self._stopping)
        guarded = (self._odom_required and self._state is not None and self._state.armed
                   and now < self._deadline and not self._stopping)
        command = command[:12] + bytes((int(auto) | (int(guarded) << 1), 0, 0, 0))
        seq = self._send(Kind.CMD, command)
        if seq:
            self._sent[seq] = now
        return seq

    def _prune_rtts(self, now: float) -> None:
        while self._rtts and now - self._rtts[0][0] > METRICS_WINDOW:
            self._rtts.popleft()

    def state_latency_s(self) -> float:
        """Estimate one-way STATE latency from the median recent CMD round trip."""
        self._prune_rtts(self._clock())
        return median(rtt_ms for _, rtt_ms in self._rtts) / 2000 if self._rtts else 0.0

    def status(self) -> dict:
        """Report link health and rolling STATE loss and echoed CMD latency."""
        now = self._clock()
        while self._received and now - self._received[0] >= METRICS_WINDOW:
            self._received.popleft()
        self._prune_rtts(now)
        expected = 0
        if self._started_at is not None:
            elapsed = min(METRICS_WINDOW, now - self._started_at)
            expected = math.floor(elapsed / PERIOD + 1e-9)
        loss = max(0, expected - len(self._received)) / expected if expected else 0.0
        rtts = sorted(rtt for _, rtt in self._rtts)
        state = self._state if now < self._deadline else None
        reason = 'unlinked'
        if state is not None:
            reason = (
                STOP_REASONS[state.stop_reason] if state.stop_reason < len(STOP_REASONS)
                else 'unknown'
            )
        return {
            'version': 3,
            'linked': state is not None,
            'armed': state.armed if state else False,
            'motion_enabled': state.motion_enabled if state else False,
            'auto_locked': state.auto_locked if state else False,
            'control_source': (
                'unavailable' if state is None else 'ps4' if state.ps4_selected else 'rviz'
            ),
            'ps4_receiver_ready': state.ps4_receiver_ready if state else None,
            'ps4_connected': state.ps4_connected if state else None,
            'ps4_active': state.ps4_active if state else None,
            'lease_age_ms': state.lease_age_ms if state else None,
            'stop_reason': reason,
            'rtt_ms_p95': rtts[math.ceil(len(rtts) * 0.95) - 1] if rtts else None,
            'loss': loss,
            'state_age_s': None if self._state_at is None else now - self._state_at,
            'boot_id': self._boot_id,
        }

    def close(self) -> None:
        """Send four sequenced STOP packets at the command rate and close the socket."""
        if self._socket is None:
            return
        if self._session_id:
            for index in range(4):
                if index:
                    time.sleep(PERIOD)
                self._send(Kind.STOP)
        self._socket.close()
        self._socket = None
