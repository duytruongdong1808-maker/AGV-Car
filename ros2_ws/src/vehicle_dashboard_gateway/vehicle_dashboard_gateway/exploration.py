"""Pure lifecycle for a gateway-owned autonomous mapping session."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from .frontier import Viewpoint


@dataclass(frozen=True, slots=True)
class ExplorationProgress:
    attempts: int
    attempted_xy: tuple[tuple[float, float], ...]
    elapsed_s: float


@dataclass(slots=True)
class ExplorationRun:
    """Track session ownership without depending on ROS action types."""

    max_attempts: int = 30
    timeout_s: float = 900.0
    map_timeout_s: float = 3.0
    state: str = 'idle'
    reason: str | None = None
    attempts: int = 0
    session_id: int = 0
    started_at: float | None = None
    _current_goal_id: str | None = None
    _current_viewpoint: Viewpoint | None = None
    _goal_pending: bool = False
    _goal_accepted: bool = False
    _wait_map_receipt: int | None = None
    _map_deadline: float | None = None
    _map_wait_reason: str | None = None
    _selection_due: bool = False
    _terminal_state: str = 'stopped'
    _attempted: list[tuple[float, float]] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.max_attempts <= 0:
            raise ValueError('max_attempts must be positive')
        if (
            not math.isfinite(self.timeout_s)
            or not math.isfinite(self.map_timeout_s)
            or self.timeout_s <= 0.0
            or self.map_timeout_s <= 0.0
        ):
            raise ValueError('exploration timeouts must be finite and positive')

    @property
    def current_goal_id(self) -> str | None:
        return self._current_goal_id

    @property
    def current_viewpoint(self) -> Viewpoint | None:
        return self._current_viewpoint

    @property
    def goal_pending(self) -> bool:
        return self._goal_pending

    @property
    def waiting_for_map(self) -> bool:
        return self._wait_map_receipt is not None

    @property
    def selection_due(self) -> bool:
        return self._selection_due and self.state == 'running'

    @property
    def attempted_xy(self) -> tuple[tuple[float, float], ...]:
        return tuple(self._attempted)

    @property
    def can_start(self) -> bool:
        return self.state in {'idle', 'completed', 'blocked', 'stopped'}

    @property
    def active(self) -> bool:
        return self.state in {'running', 'stopping'}

    def progress(self, now: float) -> ExplorationProgress:
        elapsed_s = 0.0 if self.started_at is None else max(0.0, now - self.started_at)
        return ExplorationProgress(self.attempts, self.attempted_xy, elapsed_s)

    def start(
        self, *, session_id: int, now: float, map_receipt: int,
        progress: ExplorationProgress | None = None,
    ) -> bool:
        if (
            not self.can_start
            or self._current_goal_id is not None
            or not math.isfinite(now)
            or session_id <= 0
            or map_receipt < 0
        ):
            return False
        self.state = 'running'
        self.reason = None
        self.attempts = 0 if progress is None else progress.attempts
        self.session_id = session_id
        self.started_at = now if progress is None else now - progress.elapsed_s
        self._current_goal_id = None
        self._current_viewpoint = None
        self._goal_pending = False
        self._goal_accepted = False
        self._wait_map_receipt = map_receipt
        self._map_deadline = now + self.map_timeout_s
        self._map_wait_reason = 'exploration start'
        self._selection_due = False
        self._terminal_state = 'stopped'
        self._attempted = [] if progress is None else list(progress.attempted_xy)
        return True

    def begin_goal(self, viewpoint: Viewpoint, request_id: str, now: float = 0.0) -> bool:
        if self.state != 'running' or self._current_goal_id is not None or self.waiting_for_map:
            return False
        if self.started_at is None or not math.isfinite(now):
            return False
        if now - self.started_at >= self.timeout_s:
            self.block('exploration time limit reached')
            return False
        if self.attempts >= self.max_attempts:
            self.block('maximum goal attempts reached')
            return False
        self.attempts += 1
        self._current_goal_id = request_id
        self._current_viewpoint = viewpoint
        self._goal_pending = True
        self._goal_accepted = False
        self._selection_due = False
        return True

    def goal_response(
        self,
        request_id: str,
        *,
        accepted: bool,
        now: float | None = None,
        map_receipt: int | None = None,
    ) -> bool:
        if self._current_goal_id != request_id or not self._goal_pending:
            return False
        self._goal_pending = False
        if not accepted:
            self._record_current_attempt()
            self._clear_current_goal()
            if self.state == 'stopping':
                self._finish_stop()
            elif self.attempts >= self.max_attempts:
                self.block('maximum goal attempts reached')
            elif (
                now is None
                or not math.isfinite(now)
                or map_receipt is None
                or map_receipt < 0
            ):
                self.block('goal rejection has no valid map receipt baseline')
            else:
                self._wait_map_receipt = map_receipt
                self._map_deadline = now + self.map_timeout_s
                self._map_wait_reason = 'goal rejection'
                self._selection_due = False
            return False
        self._goal_accepted = True
        return self.state == 'stopping'

    def goal_result(
        self,
        request_id: str,
        *,
        outcome: str,
        now: float,
        map_receipt: int,
    ) -> None:
        if (
            self._current_goal_id != request_id
            or self._goal_pending
            or not self._goal_accepted
        ):
            return
        self._record_current_attempt()
        self._clear_current_goal()
        if self.state == 'stopping':
            self._finish_stop()
            return
        if outcome == 'succeeded':
            self._wait_map_receipt = map_receipt
            self._map_deadline = now + self.map_timeout_s
            self._map_wait_reason = 'arrival'
        elif outcome in {'failed', 'canceled'}:
            if self.attempts >= self.max_attempts:
                self.block('maximum goal attempts reached')
            else:
                self._wait_map_receipt = map_receipt
                self._map_deadline = now + self.map_timeout_s
                self._map_wait_reason = 'goal result'
        else:
            raise ValueError('outcome must be succeeded, canceled or failed')

    def observe_map(self, *, map_receipt: int, now: float) -> bool:
        if self._wait_map_receipt is None or map_receipt <= self._wait_map_receipt:
            return False
        if self._map_deadline is None or now > self._map_deadline:
            self.stop(self._map_timeout_message())
            return False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        self._selection_due = True
        return True

    def tick(self, *, now: float) -> bool:
        """Apply session and map-observation deadlines; return whether to cancel."""
        if self.started_at is not None and self.active and now - self.started_at >= self.timeout_s:
            return self.stop('exploration time limit reached', terminal_state='blocked')
        if self._map_deadline is not None and now >= self._map_deadline:
            return self.stop(self._map_timeout_message())
        return False

    def stop(self, reason: str, *, terminal_state: str = 'stopped') -> bool:
        if terminal_state not in {'stopped', 'blocked', 'paused'}:
            raise ValueError('terminal_state must be stopped, blocked or paused')
        if not self.active:
            if self.state == 'paused':
                self.state = terminal_state
                self.reason = reason
            return False
        self.reason = reason
        self._terminal_state = terminal_state
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        if self._current_goal_id is not None:
            self.state = 'stopping'
            return True
        self.state = terminal_state
        return False

    def pause(self) -> bool:
        """Cancel the current goal and preserve this run for a later resume."""
        if self.state != 'running':
            return False
        return self.stop('operator paused exploration', terminal_state='paused')

    def resume(self, *, now: float, map_receipt: int) -> bool:
        """Resume a settled paused session without clearing attempts or targets."""
        if (
            self.state != 'paused'
            or not math.isfinite(now)
            or self._goal_pending
            or map_receipt < 0
        ):
            return False
        if self.started_at is None or now - self.started_at >= self.timeout_s:
            self.state = 'blocked'
            self.reason = 'exploration time limit reached'
            self._selection_due = False
            return False
        self.state = 'running'
        self.reason = None
        if self._current_goal_id is not None and self._goal_accepted:
            self._selection_due = False
            self._wait_map_receipt = None
            self._map_deadline = None
            self._map_wait_reason = None
            return True
        self._wait_map_receipt = map_receipt
        self._map_deadline = now + self.map_timeout_s
        self._map_wait_reason = 'exploration resume'
        self._selection_due = False
        return True

    def goal_paused(self, request_id: str) -> bool:
        """Settle an intentional pause while retaining its current frontier goal."""
        if (
            self.state != 'stopping'
            or self._terminal_state != 'paused'
            or self._current_goal_id != request_id
            or self._goal_pending
            or not self._goal_accepted
        ):
            return False
        self.state = 'paused'
        self.reason = 'operator paused exploration'
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        return True

    def resume_goal_rejected(self, request_id: str, reason: str) -> bool:
        """Block a retained mission if Nav2 rejects its same-goal resubmission."""
        if (
            self.state != 'running'
            or self._current_goal_id != request_id
            or self._goal_pending
            or not self._goal_accepted
        ):
            return False
        self._clear_current_goal()
        self.state = 'blocked'
        self.reason = reason
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        return True

    def cancel_held_goal(
        self,
        request_id: str,
        reason: str,
        *,
        terminal_state: str = 'stopped',
    ) -> bool:
        """Clear a retained goal after its Nav2 action already settled."""
        if terminal_state not in {'stopped', 'blocked'}:
            raise ValueError('terminal_state must be stopped or blocked')
        if (
            self.state not in {'running', 'stopping', 'paused'}
            or self._current_goal_id != request_id
            or self._goal_pending
        ):
            return False
        self._record_current_attempt()
        self._clear_current_goal()
        self.state = terminal_state
        self.reason = reason
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        return True

    def block(self, reason: str) -> bool:
        if self.active:
            return self.stop(reason, terminal_state='blocked')
        self.state = 'blocked'
        self.reason = reason
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None
        return False

    def complete(self, reason: str = 'No reachable unexplored area') -> None:
        if self.state == 'running' and self._current_goal_id is None:
            self.state = 'completed'
            self.reason = reason
            self._selection_due = False
            self._wait_map_receipt = None
            self._map_deadline = None
            self._map_wait_reason = None

    def target_became_unsafe(self) -> bool:
        if self.state != 'running' or self._current_goal_id is None:
            return False
        return self.block('selected viewpoint became unsafe')

    def snapshot(self, *, can_start: bool) -> dict[str, object]:
        return {
            'state': self.state,
            'reason': self.reason,
            'attempts': self.attempts,
            'canStart': can_start,
            'waitingForMap': self.waiting_for_map,
        }

    def _record_current_attempt(self) -> None:
        viewpoint = self._current_viewpoint
        if viewpoint is not None:
            self._attempted.append((viewpoint.x, viewpoint.y))

    def _clear_current_goal(self) -> None:
        self._current_goal_id = None
        self._current_viewpoint = None
        self._goal_pending = False
        self._goal_accepted = False

    def _finish_stop(self) -> None:
        self.state = self._terminal_state
        self._selection_due = False
        self._wait_map_receipt = None
        self._map_deadline = None
        self._map_wait_reason = None

    def _map_timeout_message(self) -> str:
        if self._map_wait_reason == 'exploration start':
            return 'map did not update after exploration start'
        if self._map_wait_reason == 'goal result':
            return 'map did not update after goal result'
        if self._map_wait_reason == 'goal rejection':
            return 'map did not update after rejected goal'
        if self._map_wait_reason == 'exploration resume':
            return 'map did not update after exploration resume'
        return 'map did not update after arrival'
