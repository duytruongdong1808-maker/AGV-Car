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

"""Manage a v4 drive session over a pluggable nonblocking transport."""

from collections import deque
import math
import secrets
import socket
from statistics import median
import time
from typing import Protocol

from .drive_link import (
    COMMAND, MAX_DATAGRAM, NONCE_SIZE, SOURCE, STATE, WELCOME, ControlSource, Kind, State,
    decode, encode,
)
from .navigation_readiness import ODOMETRY_MAX_AGE_SECONDS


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


class _Transport(Protocol):
    """Minimal packet transport consumed by DriveSession."""

    @property
    def ready(self) -> bool: ...

    @property
    def connected(self) -> bool: ...

    def send(self, packet: bytes) -> bool: ...

    def recv(self): ...

    def close(self) -> None: ...


class _UdpTransport:
    """Compatibility adapter preserving the existing connected UDP behavior."""

    def __init__(self, peer: tuple[str, int]) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.setblocking(False)
            self.socket.connect(peer)
        except OSError:
            self.socket.close()
            raise

    @property
    def ready(self) -> bool:
        return True

    @property
    def connected(self) -> bool:
        return self.socket is not None

    def send(self, packet: bytes) -> bool:
        sent = self.socket.send(packet)
        # Legacy send-only test doubles returned None while accepting packets.
        return sent is None or sent == len(packet)

    def recv(self):
        try:
            return self.socket.recv(MAX_DATAGRAM + 1)
        except BlockingIOError:
            return None

    def close(self) -> None:
        if self.socket is not None:
            self.socket.close()
            self.socket = None


class DriveSession:
    """Exchange commands and feedback with a single drive-link peer."""

    def __init__(
        self,
        secret: bytes | None,
        peer: tuple[str, int],
        clock=time.monotonic,
        *,
        transport: _Transport | None = None,
        observe_only: bool = False,
        require_auto_for_motion: bool = False,
    ) -> None:
        """Initialize a session which connects on its first tick if a secret is loaded."""
        self._fault_id = 0
        self._fault_nonce = b''
        self._fault_pending = False
        self._proof_until = 0.0
        self._rearmed_after_fault = False
        self._hello_at = -math.inf
        self._join_at: float | None = None
        self._secret = secret
        self._peer = peer
        self._clock = clock
        self._transport: _Transport | None = transport
        self._observe_only = bool(observe_only)
        self._require_auto_for_motion = bool(require_auto_for_motion)
        self._nonce = b''
        self._deadline = -math.inf
        self._boot_id: int | None = None
        self._state_at: float | None = None
        self._capture_sample_us: int | None = None
        self._capture_earliest_at: float | None = None
        self._capture_started_at: float | None = None
        self._capture_age_at: float | None = None
        self._capture_age_sampled_at: float | None = None
        self._started_at: float | None = None
        self._received: deque[float] = deque()
        self._reset_session()

    @property
    def _socket(self):
        """Expose the legacy UDP handle for callers that historically injected it."""
        if isinstance(self._transport, _UdpTransport):
            return self._transport.socket
        return None

    @_socket.setter
    def _socket(self, value) -> None:
        if value is None:
            if isinstance(self._transport, _UdpTransport):
                self._transport.socket = None
            return
        if self._transport is None or isinstance(self._transport, _UdpTransport):
            adapter = object.__new__(_UdpTransport)
            adapter.socket = value
            self._transport = adapter

    @property
    def transport(self) -> _Transport | None:
        return self._transport

    def _reset_session(self) -> None:
        self._session_id = 0
        self._incoming_seq = self._outgoing_seq = 1
        self._lease_s = 0.0
        self._boot_id = None
        self._state_at = None
        self._state: State | None = None
        self._command = ZERO
        self._auto = False
        self._odom_required = False
        self._command_at = -math.inf
        self._sent: dict[int, float] = {}
        self._join_at = None
        self._capture_sample_us = None
        self._capture_earliest_at = None
        self._capture_started_at = None
        self._capture_age_at = None
        self._capture_age_sampled_at = None
        self._rtts: deque[tuple[float, float]] = deque()
        self._arm_until = -math.inf
        self._prime_seq = 0
        self._stopping = False
        self._stop_retries = 0

    def _hello(self, now: float) -> None:
        self._reset_session()
        self._deadline = now + STATE_TIMEOUT
        self._hello_at = now
        self._nonce = secrets.token_bytes(NONCE_SIZE)
        if self._transport is None:
            try:
                self._transport = _UdpTransport(self._peer)
            except OSError:
                return
        self._send(Kind.HELLO, self._nonce)

    def _send(self, kind: Kind, payload: bytes = b'') -> int:
        assert self._transport is not None and self._secret is not None
        if kind is Kind.ARM and self._observe_only:
            return 0
        if kind not in (Kind.HELLO, Kind.JOIN):
            self._outgoing_seq += 1
        seq = self._outgoing_seq
        try:
            sent = self._transport.send(
                encode(self._secret, kind, self._session_id, seq, payload)
            )
        except OSError:
            if getattr(self._transport, 'disconnected', False):
                self._lose_transport()
            return 0
        if not sent:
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
                    if self._send(Kind.JOIN, packet.payload) and self._join_at is None:
                        self._join_at = now
                return None
            if packet.kind != Kind.WELCOME or not packet.session_id or packet.seq != 1:
                return None
            nonce, boot_id, _, _, lease_stop_ms, _ = WELCOME.unpack(packet.payload)
            caps = getattr(self._transport, 'capabilities', None)
            expected_boot_id = getattr(caps, 'boot_id', None)
            if nonce == self._nonce and (
                expected_boot_id is None or boot_id == expected_boot_id
            ):
                self._session_id = packet.session_id
                self._boot_id = boot_id
                self._lease_s = lease_stop_ms / 1000
                if self._fault_pending and self._nonce != self._fault_nonce:
                    self.disarm()
                self._deadline = now + STATE_TIMEOUT
                if self._started_at is None:
                    self._started_at = now
            return None
        if packet.kind != Kind.STATE:
            return None
        sample = State(*STATE.unpack(packet.payload))
        if not all(math.isfinite(value) for value in sample[6:12]):
            return None
        self._incoming_seq = packet.seq
        if sample.boot_id != self._boot_id:
            if self._capture_sample_us is not None:
                # The firmware micros clock is boot-scoped. Rejoin before
                # trusting acquisition times from the restarted clock.
                self._hello(now)
                return None
            self._boot_id = sample.boot_id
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
        # sample_us is the firmware acquisition clock, not a host receipt
        # timestamp. Anchor it conservatively to the nonce-bound JOIN: the
        # firmware marks snapshots stale at 250 ms, so the first admissible
        # sample cannot predate JOIN by more than that. Then require a strictly
        # advancing 32-bit counter (including wrap) for new odometry.
        advancing = False
        if self._join_at is not None:
            if self._capture_sample_us is None and sample.odom_valid:
                self._capture_sample_us = sample.sample_us
                self._capture_started_at = now
                self._capture_age_sampled_at = now
                earliest_capture = self._join_at - 0.251
                if sent_at is not None:
                    earliest_capture = max(earliest_capture, sent_at - 0.251)
                self._capture_earliest_at = earliest_capture
                self._capture_age_at = max(0.0, now - earliest_capture)
                advancing = True
            elif self._capture_sample_us is not None and sample.odom_valid:
                delta_us = (sample.sample_us - self._capture_sample_us) & 0xFFFFFFFF
                if 0 < delta_us < 0x80000000:
                    self._capture_sample_us = sample.sample_us
                    # Account for up to 1000 ppm relative clock drift in the
                    # conservative age bound; never let a duplicate refresh
                    # it or discard a tighter previous CMD causal bound.
                    earliest_capture = self._capture_earliest_at + delta_us / 1_000_000 * 0.999
                    if sent_at is not None:
                        earliest_capture = max(earliest_capture, sent_at - 0.251)
                    self._capture_earliest_at = earliest_capture
                    self._capture_age_at = max(0.0, now - earliest_capture)
                    self._capture_age_sampled_at = now
                    advancing = True
        if advancing and self._transport is not None:
            anchor = getattr(self._transport, 'capture_earliest_at', None)
            if anchor is not None:
                earliest = anchor(sample.sample_us, now)
                if earliest is not None:
                    self._capture_earliest_at = max(self._capture_earliest_at, earliest)
                    self._capture_age_at = now - self._capture_earliest_at
        if sent_at is not None and now - sent_at <= METRICS_WINDOW:
            self._rtts.append((now, (now - sent_at) * 1000))
            if self._prime_seq and sample.last_cmd_seq >= self._prime_seq and (
                now < self._arm_until and now - sent_at < self._lease_s and not sample.armed
                and not self._observe_only
                and (not self._require_auto_for_motion
                     or (not sample.ps4_selected and not sample.ps4_active))
            ):
                if self._send(Kind.ARM):
                    self._arm_until = -math.inf
        if sample.armed:
            self._arm_until = -math.inf
        else:
            self._auto = False
            self._command_at = -math.inf
            self._stopping = False
        return sample if advancing else None

    def set_command(self, vx: float, vy: float, wz: float) -> None:
        """Remember a ROS command during an active armed session."""
        if self._observe_only:
            self._command = ZERO
            self._command_at = -math.inf
            return
        if self._fault_pending or self._state is None or not self._state.armed or self._stopping:
            return
        now = self._clock()
        if (self._require_auto_for_motion and (vx != 0.0 or vy != 0.0 or wz != 0.0)
                and not self._usb_motion_proven(now)):
            self._command = ZERO
            self._command_at = -math.inf
            return
        self._command = ZERO
        if all(math.isfinite(value) for value in (vx, vy, wz)):
            try:
                self._command = COMMAND.pack(vx, vy, wz, 0)
            except OverflowError:
                pass
        self._command_at = now

    def set_auto(self, requested: bool) -> None:
        """Remember the requested mode; every CMD also checks the live armed link."""
        if self._observe_only or not requested:
            self._auto = False
            return
        now = self._clock()
        state = self._state if now < self._deadline else None
        if (self._require_auto_for_motion and
                (state is None or not state.armed or state.ps4_selected or state.ps4_active)):
            self._auto = False
            return
        self._auto = True

    def set_odom_required(self, required: bool) -> None:
        """Ask the firmware to stop if odometry fails while ROS drives on its own.

        Return home runs in Manual mode (PS4 may still take over), so it cannot
        use the Auto flag. Flag bit 1 makes the firmware apply the same IMU and
        odometry check without locking the PS4 out.
        """
        self._odom_required = bool(required)

    @property
    def stop_burst_pending(self) -> bool:
        """True while STOP retries are still queued, even if STATE is disarmed."""
        return self._stop_retries > 0

    def set_control_source(self, source: str) -> bool:
        """Request a firmware source change only from a fresh disarmed state."""
        if self._observe_only or source not in {'rviz', 'ps4'}:
            return False
        now = self._clock()
        state = self._state if now < self._deadline else None
        if (
            state is None or state.armed or self._stopping or self._stop_retries
            or now < self._arm_until or self._transport is None
            or not self._transport.connected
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
        if self._observe_only or self._fault_pending:
            return False
        now = self._clock()
        if self._state is None or now >= self._deadline or self._stopping or self._stop_retries:
            return False
        if self._require_auto_for_motion and self._state.ps4_selected:
            return False
        self._rearmed_after_fault = True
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

    def confirm_fault_disarm(self, fault_id: int) -> float:
        """Return a conservative deadline for proof, or zero while locked.

        A new nonce handshake is the causal barrier: even a delayed valid
        pre-fault STATE cannot be from the newly challenged session. Only a
        live control snapshot from that session can encode OperatorStop.
        Bound transport delay by the time since HELLO, not packet receipt.
        """
        now = self._clock()
        if fault_id <= 0 or fault_id < self._fault_id:
            return 0.0
        if fault_id > self._fault_id:
            self._fault_id = fault_id
            self._fault_nonce = self._nonce
            self._rearmed_after_fault = False
            self._fault_pending = True
            self._proof_until = 0.0
            self.disarm()
            return 0.0
        if not self._fault_pending:
            if self._rearmed_after_fault:
                return 0.0
            if now < self._proof_until and self._state and not self._state.armed:
                return self._proof_until
            self._fault_pending = True
            self._fault_nonce = self._nonce
        if not self._secret:
            return 0.0
        if self._nonce == self._fault_nonce or now >= self._hello_at + STATE_TIMEOUT:
            if not self._stop_retries:
                self._hello(now)
            return 0.0
        state = self._state
        if self._session_id and state is not None and now < self._deadline:
            if (not state.armed and not state.motion_enabled
                    and state.stop_reason == STOP_REASONS.index('operator_stop')):
                self._fault_pending = False
                self._proof_until = self._hello_at + STATE_TIMEOUT
                return self._proof_until
            if not self._stop_retries:
                self.disarm()
        return 0.0

    def poll_feedback(self) -> State | None:
        """Drain established STATE traffic between command ticks without priming ARM."""
        now = self._clock()
        if (not self._session_id or now >= self._deadline or now < self._arm_until
                or self._stopping or self._stop_retries or self._fault_pending):
            return None
        return self._valid_odometry(self._drain_feedback(now))

    def _drain_feedback(self, now: float) -> State | None:
        if self._transport is None:
            return None
        latest = None
        for _ in range(64):
            try:
                result = self._transport.recv()
            except OSError:
                if getattr(self._transport, 'disconnected', False):
                    self._lose_transport()
                break
            if result is None:
                break
            data = result.data if hasattr(result, 'data') else result
            sample = self._receive(data, now)
            if sample is not None:
                latest = sample

        return latest

    def _valid_odometry(self, latest: State | None) -> State | None:
        if latest is not None and latest.odom_valid and all(
            math.isfinite(value) for value in latest[6:12]
        ) and self.state_capture_age_s() is not None \
                and self.state_capture_age_s() <= ODOMETRY_MAX_AGE_SECONDS:
            # STATE supplies an absolute pose in the current boot's odom frame.
            return latest
        return None

    def tick(self) -> State | None:
        """Receive new feedback, send the next keepalive, and return new valid odometry."""
        if self._secret is None:
            return None
        now = self._clock()
        if self._transport is not None and not self._transport.ready:
            self._drain_feedback(now)
            if not self._transport.ready:
                return None
        if self._transport is not None and not self._transport.connected:
            return None
        if now >= self._deadline:
            self._hello(now)
        if self._transport is None or not self._transport.connected:
            return None
        latest = self._drain_feedback(now)
        if self._observe_only:
            self._auto = False
            self._command = ZERO
            self._command_at = -math.inf
            if (self._state is not None and self._state.armed and self._session_id
                    and not self._stopping and not self._stop_retries):
                self.disarm()
                return self._valid_odometry(latest)
        self._sent = {
            seq: sent for seq, sent in self._sent.items() if now - sent <= METRICS_WINDOW
        }
        capture_age = self.state_capture_age_s()
        if (self._capture_started_at is not None and self._state is not None
                and not self._state.armed and not self._state.motion_enabled
                and not self._auto and not self._fault_pending
                and not self._stopping and not self._stop_retries
                and now >= self._arm_until
                and now < self._deadline
                and now - self._capture_started_at >= 60.0
                and capture_age is not None and capture_age > 0.35):
            # The remote is disarmed, so renew the existing nonce-bound time
            # anchor before bounded clock drift can age odometry out.
            self._hello(now)
            return None
        if self._auto and (
            capture_age is None or capture_age > ODOMETRY_MAX_AGE_SECONDS
        ):
            # An armed autonomous lease may not outlive the acquisition-time
            # proof. Disarm once; a later fresh packet never resumes it.
            self.disarm()
        if self._stop_retries:
            self._stop_retries -= 1
            self._send(Kind.STOP)
        elif not self._fault_pending and not self._stopping and self._state is not None:
            if self._state.armed:
                command = self._command if now - self._command_at <= COMMAND_TIMEOUT else ZERO
                self._send_command(command, now)
            elif now < self._arm_until:
                seq = self._send_command(ZERO, now)
                self._prime_seq = self._prime_seq or seq

        return self._valid_odometry(latest)

    def state_capture_age_s(self) -> float | None:
        """Return a conservative upper bound on the last firmware sample age."""
        if self._capture_age_at is None or self._capture_age_sampled_at is None:
            return None
        return self._capture_age_at + max(0.0, self._clock() - self._capture_age_sampled_at)

    def _send_command(self, command: bytes, now: float) -> int:
        if self._observe_only:
            command = ZERO
        elif (self._require_auto_for_motion
              and any(value != 0.0 for value in COMMAND.unpack(command)[:3])
              and not self._usb_motion_proven(now)):
            command = ZERO
        auto = (not self._observe_only and self._auto
                and self._state is not None and self._state.armed
                and now < self._deadline and not self._stopping)
        guarded = (self._odom_required and self._state is not None and self._state.armed
                   and now < self._deadline and not self._stopping)
        command = command[:12] + bytes((int(auto) | (int(guarded) << 1), 0, 0, 0))
        seq = self._send(Kind.CMD, command)
        if seq:
            self._sent[seq] = now
        return seq

    def _usb_motion_proven(self, now: float) -> bool:
        """Require fresh firmware RViz, Auto, motion and PS4 interlock proof."""
        state = self._state
        return (
            self._require_auto_for_motion
            and state is not None
            and now < self._deadline
            and state.armed
            and state.motion_enabled
            and state.auto_locked
            and not state.ps4_selected
            and not state.ps4_active
            and self.state_capture_age_s() is not None
            and self.state_capture_age_s() <= ODOMETRY_MAX_AGE_SECONDS
        )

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
            # No fresh STATE means these firmware states are unknown. In
            # particular, a lost link is not evidence that the board disarmed.
            'armed': state.armed if state else None,
            'motion_enabled': state.motion_enabled if state else None,
            'auto_locked': state.auto_locked if state else None,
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
            'state_age_s': (
                None if self._state_at is None else max(
                    now - self._state_at, self.state_capture_age_s() or 0.0,
                )
            ),
            'boot_id': self._boot_id,
        }

    def close(self) -> None:
        """Send four sequenced STOP packets at the command rate and close transport."""
        if self._transport is None:
            return
        if self._session_id:
            for index in range(4):
                if index:
                    time.sleep(PERIOD)
                self._send(Kind.STOP)
        self._transport.close()
        self._transport = None

    def drain_transport_events(self):
        """Return non-DRIVE records for the ROS-side single dispatcher."""
        if self._transport is None:
            return ()
        take_events = getattr(self._transport, 'take_events', None)
        return take_events() if callable(take_events) else ()

    def _lose_transport(self) -> None:
        """Expire this proof immediately after an explicit USB transport loss."""
        self._reset_session()
        self._deadline = -math.inf
        self._hello_at = -math.inf
        self._nonce = b''
