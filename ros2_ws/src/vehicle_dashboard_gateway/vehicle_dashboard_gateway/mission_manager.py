"""Track a single navigation goal through a terminal result."""

from __future__ import annotations

import math
from typing import Mapping


class MissionManager:
    """Track one explicit goal; safety stops never resume it."""

    _TERMINAL_STATES = {'goal_reached', 'blocked', 'canceled', 'fault'}

    def __init__(self) -> None:
        self.state = 'idle'
        self.mission_id: str | None = None
        self.goal: dict[str, float] | None = None
        self.source: str | None = None
        self.reason: str | None = None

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
        return True

    def goal_accepted(self) -> bool:
        if self.state != 'planning':
            return False
        self.state = 'navigating'
        self.reason = None
        return True

    def goal_rejected(self, reason: str) -> bool:
        if self.state != 'planning':
            return False
        self._invalidate('blocked', reason)
        return False

    def goal_failed(self, reason: str) -> bool:
        if self.state not in {'planning', 'navigating'}:
            return False
        self._invalidate('blocked', reason)
        return True

    def goal_reached(self) -> bool:
        if self.state != 'navigating':
            return False
        self._invalidate('goal_reached', None)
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
            'resumeAllowed': False,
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
