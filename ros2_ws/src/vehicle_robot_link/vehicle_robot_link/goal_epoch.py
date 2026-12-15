"""Fail-closed goal identity and freshness checks for final velocity."""

import math
from dataclasses import dataclass


GOAL_COMMAND_MAX_AGE_NS = 250_000_000


@dataclass(frozen=True)
class GoalEpochState:
    """Current goal identity, lifecycle, generation and publisher authority."""

    goal_id: str
    generation: int
    active: bool
    writer_gid: bytes


class GoalEpochTracker:
    """Track one supervisor writer and reject delayed epoch messages."""

    def __init__(self) -> None:
        """Create a tracker without an admitted supervisor writer."""
        self.current: GoalEpochState | None = None

    def observe(self, message, writer_gid: bytes) -> bool:
        """Record a monotonic epoch from its established writer, if valid."""
        goal_id = getattr(message, 'goal_id', None)
        generation = getattr(message, 'generation', None)
        active = getattr(message, 'active', None)
        if (
            not isinstance(goal_id, str)
            or len(goal_id) > 128
            or type(generation) is not int
            or not 0 <= generation <= 0xFFFFFFFFFFFFFFFF
            or type(active) is not bool
            or not isinstance(writer_gid, bytes)
            or not writer_gid
        ):
            return False
        if active and not goal_id:
            return False

        current = self.current
        if current is None or writer_gid != current.writer_gid:
            if active:
                return False
            self.current = GoalEpochState(
                goal_id, generation, False, writer_gid
            )
            return True
        if generation < current.generation:
            return False
        if generation == current.generation:
            return goal_id == current.goal_id and active == current.active
        self.current = GoalEpochState(goal_id, generation, active, writer_gid)
        return True

    def matches(
        self, goal_id: str, generation: int, *, nonzero: bool
    ) -> bool:
        """Check the command identity against the latest goal epoch."""
        current = self.current
        return bool(
            current is not None
            and goal_id == current.goal_id
            and type(generation) is int
            and generation == current.generation
            and (current.active or not nonzero)
        )


def verified_goal_velocity_admissible(
    epoch: GoalEpochState | None,
    command,
    *,
    source_timestamp_ns: int,
    now_ns: int,
    previous_source_timestamp_ns: int,
    now_steady_ns: int,
    publisher_verified: bool,
) -> bool:
    """Admit fresh monitor output bound to the current goal and proof."""
    if (
        epoch is None
        or type(publisher_verified) is not bool
        or not publisher_verified
        or type(source_timestamp_ns) is not int
        or type(now_ns) is not int
        or type(previous_source_timestamp_ns) is not int
        or source_timestamp_ns <= previous_source_timestamp_ns
        or not 0 <= now_ns - source_timestamp_ns <= GOAL_COMMAND_MAX_AGE_NS
    ):
        return False
    if (
        getattr(command, 'goal_id', None) != epoch.goal_id
        or type(getattr(command, 'goal_generation', None)) is not int
        or command.goal_generation != epoch.generation
    ):
        return False

    velocity = getattr(command, 'velocity', None)
    if velocity is None:
        return False
    values = (
        getattr(getattr(velocity, 'linear', None), 'x', math.nan),
        getattr(getattr(velocity, 'linear', None), 'y', math.nan),
        getattr(getattr(velocity, 'linear', None), 'z', math.nan),
        getattr(getattr(velocity, 'angular', None), 'x', math.nan),
        getattr(getattr(velocity, 'angular', None), 'y', math.nan),
        getattr(getattr(velocity, 'angular', None), 'z', math.nan),
    )
    if not all(
        isinstance(value, (int, float)) and math.isfinite(value)
        for value in values
    ):
        return False
    nonzero = any(value != 0.0 for value in values)
    if nonzero and not epoch.active:
        return False
    if not nonzero:
        return True

    proof = getattr(command, 'sample', None)
    sequence = getattr(proof, 'sequence', None)
    steady_ns = getattr(proof, 'steady_ns', None)
    return bool(
        getattr(proof, 'clear', False) is True
        and isinstance(getattr(proof, 'instance', None), str)
        and bool(proof.instance)
        and type(sequence) is int
        and sequence > 0
        and type(steady_ns) is int
        and 0 <= now_steady_ns - steady_ns <= GOAL_COMMAND_MAX_AGE_NS
    )
