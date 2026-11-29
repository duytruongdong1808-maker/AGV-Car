"""Track a logical navigation mission across a supervised obstacle wait."""

from __future__ import annotations

import math
from typing import Mapping


class MissionManager:
    """Hold one goal while the gateway settles and verifies obstacle clearance."""

    _TERMINAL_STATES = {'goal_reached', 'blocked', 'canceled', 'fault'}

    def __init__(self, *, clearance_dwell_s: float) -> None:
        dwell = float(clearance_dwell_s)
        if not math.isfinite(dwell) or dwell <= 0.0:
            raise ValueError('obstacle clearance dwell must be positive and finite')
        self._clearance_dwell_s = dwell
        self.state = 'idle'
        self.mission_id: str | None = None
        self.goal: dict[str, float] | None = None
        self.source: str | None = None
        self.reason: str | None = None
        self.needs_cancel = False
        self._cancel_settled = False
        self._clear_since: float | None = None
        self._last_observation_id: int | None = None
        self._resume_allowed = False
        self._pause_requires_clearance = False
        self._pause_clearance_since: float | None = None
        self._pause_clearance_verified = False

    @property
    def resume_allowed(self) -> bool:
        return self._resume_allowed and self.state == 'verifying_clearance'

    @property
    def pause_requires_clearance(self) -> bool:
        return self._pause_requires_clearance

    def start(self, mission_id: str, goal: Mapping[str, float], *, source: str) -> bool:
        if self.state not in {'idle', *self._TERMINAL_STATES}:
            return False
        if not isinstance(mission_id, str) or not mission_id:
            return False
        if source not in {'navigation', 'exploration', 'return_home'}:
            return False
        normalized = self._validated_goal(goal)
        if normalized is None:
            return False
        self.state = 'planning'
        self.mission_id = mission_id
        self.goal = normalized
        self.source = source
        self.reason = None
        self.needs_cancel = False
        self._cancel_settled = False
        self._clear_since = None
        self._last_observation_id = None
        self._resume_allowed = False
        self._pause_requires_clearance = False
        self._pause_clearance_since = None
        self._pause_clearance_verified = False
        return True

    def goal_accepted(self) -> bool:
        if self.state not in {'planning', 'resuming'}:
            return False
        self.state = 'navigating'
        self.reason = None
        self.needs_cancel = False
        self._cancel_settled = False
        self._clear_since = None
        self._resume_allowed = False
        return True

    def goal_rejected(self, reason: str) -> bool:
        if self.state not in {'planning', 'resuming'}:
            return False
        self._invalidate('blocked', reason)
        return False

    def goal_failed(self, reason: str) -> bool:
        if self.state not in {
            'planning', 'navigating', 'waiting_for_obstacle', 'verifying_clearance',
            'resuming', 'paused',
        }:
            return False
        self._invalidate('blocked', reason)
        return True

    def goal_reached(self) -> bool:
        if self.state not in {
            'navigating', 'waiting_for_obstacle', 'paused',
        }:
            return False
        self._invalidate('goal_reached', None)
        return True

    def obstacle_detected(self, *, now: float) -> bool:
        if self.state not in {'planning', 'navigating', 'resuming'} or not math.isfinite(now):
            return False
        self.state = 'waiting_for_obstacle'
        self.reason = 'route is blocked by the Collision Monitor'
        self.needs_cancel = True
        self._cancel_settled = False
        self._clear_since = None
        self._last_observation_id = None
        self._resume_allowed = False
        return True

    def cancellation_settled(self) -> bool:
        if self.state not in {'waiting_for_obstacle', 'paused'} or not self.needs_cancel:
            return False
        self.needs_cancel = False
        self._cancel_settled = True
        return True

    def observe_clearance(
        self,
        *,
        valid: bool,
        clear: bool,
        now: float,
        observation_id: int,
    ) -> bool:
        waiting = self.state == 'waiting_for_obstacle'
        paused_for_obstacle = (
            self.state == 'paused' and self._pause_requires_clearance
        )
        if (
            not (waiting or paused_for_obstacle)
            or not self._cancel_settled
            or not math.isfinite(now)
            or isinstance(observation_id, bool)
            or not isinstance(observation_id, int)
            or observation_id < 0
        ):
            return False
        if (
            self._last_observation_id is not None
            and observation_id <= self._last_observation_id
        ):
            return False
        self._last_observation_id = observation_id
        if not valid:
            self._invalidate('fault', 'obstacle clearance observation is stale or invalid')
            return False
        if not clear:
            if waiting:
                self._clear_since = None
            else:
                self._pause_clearance_since = None
                self._pause_clearance_verified = False
            return False
        if waiting:
            if self._clear_since is None:
                self._clear_since = now
                return False
            if now - self._clear_since < self._clearance_dwell_s:
                return False
            self.state = 'verifying_clearance'
            self.reason = None
            self._resume_allowed = True
            return True
        if self._pause_clearance_since is None:
            self._pause_clearance_since = now
            return False
        if now - self._pause_clearance_since < self._clearance_dwell_s:
            return False
        self._pause_clearance_verified = True
        return True

    def begin_resume(self, *, readiness_ok: bool) -> bool:
        if self.state != 'verifying_clearance' or not self.resume_allowed:
            return False
        if not readiness_ok:
            self._invalidate('fault', 'mission readiness was lost before resume')
            return False
        self.state = 'resuming'
        self._resume_allowed = False
        self.reason = None
        return True

    def pause(self) -> bool:
        if self.state not in {
            'planning', 'navigating', 'waiting_for_obstacle', 'verifying_clearance',
        }:
            return False
        active_goal = self.state in {'planning', 'navigating'}
        self._pause_requires_clearance = self.state in {
            'waiting_for_obstacle', 'verifying_clearance',
        }
        self._pause_clearance_since = None
        self._pause_clearance_verified = False
        self.state = 'paused'
        self.reason = 'operator paused the mission'
        self.needs_cancel = active_goal or self.needs_cancel
        self._cancel_settled = not self.needs_cancel
        self._clear_since = None
        self._resume_allowed = False
        return True

    def resume_explicit(self, *, readiness_ok: bool) -> bool:
        if self.state != 'paused' or not self._cancel_settled:
            return False
        if self._pause_requires_clearance and not self._pause_clearance_verified:
            return False
        if not readiness_ok:
            self._invalidate('fault', 'mission readiness is not valid for explicit resume')
            return False
        self.state = 'resuming'
        self.reason = None
        self._pause_requires_clearance = False
        self._pause_clearance_since = None
        self._pause_clearance_verified = False
        return True

    def invalidate(self, cause: str, *, terminal_state: str) -> None:
        if cause not in {
            'stop', 'cancel', 'disarm', 'session_loss', 'stale_sensors',
            'localization_loss', 'hardware_fault', 'mode_change',
        }:
            raise ValueError('unsupported mission invalidation cause')
        if terminal_state not in {'canceled', 'blocked', 'fault'}:
            raise ValueError('invalid mission terminal state')
        reason = {
            'stop': 'operator stopped the mission',
            'cancel': 'operator canceled the mission',
            'disarm': 'drive was disarmed',
            'session_loss': 'operator session was lost or replaced',
            'stale_sensors': 'required sensor data became stale',
            'localization_loss': 'localization or TF was lost',
            'hardware_fault': 'a hardware safety fault occurred',
            'mode_change': 'runtime navigation mode changed',
        }[cause]
        self._invalidate(terminal_state, reason)

    def snapshot(self) -> dict[str, object]:
        return {
            'state': self.state,
            'missionId': self.mission_id,
            'source': self.source,
            'goal': dict(self.goal) if self.goal is not None else None,
            'reason': self.reason,
            'resumeAllowed': self.resume_allowed,
        }

    @staticmethod
    def _validated_goal(goal: Mapping[str, float]) -> dict[str, float] | None:
        if not isinstance(goal, Mapping) or set(goal) != {'x', 'y', 'yaw'}:
            return None
        values: dict[str, float] = {}
        for name, raw in goal.items():
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                return None
            value = float(raw)
            if not math.isfinite(value):
                return None
            values[name] = value
        if not -math.pi <= values['yaw'] <= math.pi:
            return None
        return values

    def _invalidate(self, state: str, reason: str | None) -> None:
        self.state = state
        self.reason = reason
        self._resume_allowed = False
        self._clear_since = None
        self._pause_requires_clearance = False
        self._pause_clearance_since = None
        self._pause_clearance_verified = False
