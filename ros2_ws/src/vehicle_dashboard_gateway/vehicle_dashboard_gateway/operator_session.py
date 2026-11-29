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

"""Exclusive operator lease shared by the Dashboard and native ROS clients."""

from __future__ import annotations

import math
import secrets
import threading
import time


class OperatorSession:
    """Track one command owner and fail closed while its release is settling."""

    def __init__(self, lease_timeout: float = 1.0) -> None:
        if not math.isfinite(lease_timeout) or lease_timeout <= 0.0:
            raise ValueError('operator lease timeout must be positive and finite')
        self._lease_timeout = lease_timeout
        self._lock = threading.Lock()
        self._owner_id: str | None = None
        self._lease_id: str | None = None
        self._expires_at = -math.inf
        self._release_pending = False
        self._release_started = False

    def claim(self, client_id: str, *, now: float | None = None) -> dict[str, object]:
        now = time.monotonic() if now is None else now
        if not self._valid_client_id(client_id):
            return {'granted': False, 'lease_id': '', 'reason': 'invalid client id'}
        with self._lock:
            self._expire_locked(now)
            if self._release_pending:
                return {
                    'granted': False, 'lease_id': '',
                    'reason': 'operator handoff is still stopping the robot',
                }
            if self._owner_id is not None:
                return {
                    'granted': False, 'lease_id': '',
                    'reason': 'another operator owns control',
                }
            self._owner_id = client_id
            self._lease_id = secrets.token_urlsafe(32)
            self._expires_at = now + self._lease_timeout
            return {'granted': True, 'lease_id': self._lease_id, 'reason': ''}

    def renew(
        self,
        client_id: str,
        lease_id: str,
        *,
        now: float | None = None,
    ) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            self._expire_locked(now)
            if not self._matches_locked(client_id, lease_id) or self._release_pending:
                return False
            self._expires_at = now + self._lease_timeout
            return True

    def authorize(
        self,
        client_id: str,
        lease_id: str,
        *,
        now: float | None = None,
    ) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            self._expire_locked(now)
            return (
                self._matches_locked(client_id, lease_id)
                and not self._release_pending
            )

    def begin_release(
        self,
        client_id: str,
        lease_id: str,
        *,
        now: float | None = None,
    ) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            self._expire_locked(now)
            if (
                not self._matches_locked(client_id, lease_id)
                or self._release_pending
            ):
                return False
            self._release_pending = True
            self._release_started = True
            return True

    def expire(self, *, now: float | None = None) -> str | None:
        """Begin fail-closed release after lease loss; return owner once."""
        now = time.monotonic() if now is None else now
        with self._lock:
            if self._owner_id is None or now < self._expires_at:
                return None
            self._release_pending = True
            if self._release_started:
                return None
            self._release_started = True
            return self._owner_id

    def complete_release(self, *, safe: bool) -> None:
        """Clear the lease only after the gateway confirms stop/cancel/disarm."""
        with self._lock:
            if not self._release_pending:
                return
            if safe:
                self._owner_id = None
                self._lease_id = None
                self._expires_at = -math.inf
                self._release_pending = False
                self._release_started = False
            else:
                # Keep every client read-only. The gateway may retry its
                # stop/cancel/disarm sequence without granting a new lease.
                self._release_started = False

    def state(self, *, now: float | None = None) -> dict[str, object]:
        now = time.monotonic() if now is None else now
        with self._lock:
            self._expire_locked(now)
            return {
                'owner_client_id': self._owner_id,
                'owner_present': self._owner_id is not None and not self._release_pending,
                'handoff_pending': self._release_pending,
                'lease_remaining_s': (
                    max(0.0, self._expires_at - now)
                    if self._owner_id is not None and not self._release_pending else 0.0
                ),
            }

    @staticmethod
    def _valid_client_id(client_id: str) -> bool:
        return isinstance(client_id, str) and 1 <= len(client_id) <= 128

    def _matches_locked(self, client_id: str, lease_id: str) -> bool:
        return (
            self._owner_id == client_id
            and isinstance(lease_id, str)
            and self._lease_id is not None
            and secrets.compare_digest(self._lease_id, lease_id)
        )

    def _expire_locked(self, now: float) -> None:
        if self._owner_id is not None and now >= self._expires_at:
            self._release_pending = True
