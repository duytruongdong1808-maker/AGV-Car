"""Dependency-free Nav2 lifecycle state used by the gateway."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any


@dataclass(slots=True)
class NavigationLifecycle:
    state: str = 'idle'
    progress: int = 0
    distance_remaining: float | None = None
    goal_request_id: str | None = None
    cancel_request_id: str | None = None
    initial_distance: float | None = None

    def begin_goal(self, request_id: str) -> str | None:
        if self.state in {'pending', 'active', 'canceling'}:
            return 'a navigation goal is already in progress'
        self.state = 'pending'
        self.progress = 0
        self.distance_remaining = None
        self.goal_request_id = request_id
        self.cancel_request_id = None
        self.initial_distance = None
        return None

    def goal_response(self, accepted: bool, error: str | None = None) -> dict[str, str]:
        if accepted:
            self.state = 'active'
            return {}
        self.state = 'failed'
        return {'error': error or 'Nav2 rejected the navigation goal'}

    def begin_cancel(self, request_id: str) -> str | None:
        if self.state != 'active':
            return 'no active navigation goal'
        self.state = 'canceling'
        self.cancel_request_id = request_id
        return None

    def cancel_response(self, accepted: bool) -> dict[str, str]:
        if accepted:
            return {}
        if self.state == 'canceling':
            self.state = 'active'
        self.cancel_request_id = None
        return {'error': 'Nav2 rejected the cancellation request'}

    def feedback(self, distance_remaining: float) -> None:
        remaining = float(distance_remaining)
        if not math.isfinite(remaining):
            raise ValueError('distance remaining must be finite')
        remaining = max(0.0, remaining)
        if self.initial_distance is None:
            self.initial_distance = max(remaining, 0.001)
        ratio = 1.0 - remaining / self.initial_distance
        self.progress = int(max(0.0, min(100.0, 100.0 * ratio)))
        self.distance_remaining = round(remaining, 3)

    def finish(self, outcome: str) -> None:
        if outcome not in {'succeeded', 'canceled', 'failed'}:
            raise ValueError('invalid navigation outcome')
        self.state = outcome
        if outcome == 'succeeded':
            self.progress = 100
            self.distance_remaining = 0.0
        self.cancel_request_id = None

    def snapshot(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            'state': self.state,
            'progress': self.progress,
            'distanceRemaining': self.distance_remaining,
        }
        if self.goal_request_id is not None:
            payload['requestId'] = self.goal_request_id
        if self.cancel_request_id is not None:
            payload['cancelRequestId'] = self.cancel_request_id
        return payload
