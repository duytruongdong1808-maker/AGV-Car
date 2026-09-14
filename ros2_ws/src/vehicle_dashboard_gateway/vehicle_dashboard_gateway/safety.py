"""Pure teleoperation watchdog used by the ROS gateway."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(slots=True)
class TeleopWatchdog:
    timeout: float = 0.5
    active: bool = False
    last_heartbeat: float = 0.0
    command: tuple[float, float, float] = (0.0, 0.0, 0.0)
    zero_pending: bool = False

    def heartbeat(
        self,
        now: float,
        command: tuple[float, float, float],
        deadman: bool,
    ) -> None:
        if deadman:
            self.command = command
            self.last_heartbeat = now
            self.active = True
            self.zero_pending = False
        else:
            self.stop()

    def stop(self) -> None:
        self.active = False
        self.command = (0.0, 0.0, 0.0)
        self.zero_pending = True

    def poll(self, now: float) -> tuple[float, float, float] | None:
        if self.active and now - self.last_heartbeat >= self.timeout:
            self.stop()
        if self.active:
            return self.command
        if self.zero_pending:
            self.zero_pending = False
            return (0.0, 0.0, 0.0)
        return None
