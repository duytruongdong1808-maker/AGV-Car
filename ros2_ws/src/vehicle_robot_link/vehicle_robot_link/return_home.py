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

"""Wall-clock return-home policy, independent of ROS."""


class ReturnHomePolicy:
    """Remember the first armed pose and consume one trigger per outage."""

    def __init__(self) -> None:
        """Initialize a disarmed session with no home pose."""
        self.home: dict[str, float] | None = None
        self.armed = False
        self.returning = False
        self.reason: str | None = None
        self._pending_home: dict[str, float] | None = None
        self._absent_since: float | None = None
        self._degraded_since: float | None = None
        self._outage_handled = False

    def update(
        self, now: float, *, armed: bool, present: bool, stop_reason: str = '',
        loss: float = 0.0, rtt_ms_p95: float | None = None,
        pose: dict[str, float] | None = None,
    ) -> str | None:
        """Observe inputs and return the reason for a newly qualified trigger."""
        was_armed = self.armed
        ps4_stop = stop_reason in {'ps4_takeover', 'ps4_estop'}
        self.armed = armed and not ps4_stop
        if not self.armed:
            self._absent_since = self._degraded_since = None
            self._outage_handled = False
            if self.returning:
                self.finish(stop_reason if ps4_stop else 'disarm')
            return None

        # Home is the pose at an arm edge, never one sampled while driving. An
        # arm without a map pose (SLAM not ready) leaves the next arm to try.
        if not was_armed and self.home is None:
            self.home = pose

        degraded = loss > 0.30 or (rtt_ms_p95 is not None and rtt_ms_p95 > 300)
        self._absent_since = self._since(self._absent_since, now, not present)
        self._degraded_since = self._since(self._degraded_since, now, degraded)
        if present and not degraded:
            self._outage_handled = False
        if self.returning or self._outage_handled:
            return None
        for since, duration, reason in (
            (self._absent_since, 5.0, 'l1'), (self._degraded_since, 3.0, 'l2'),
        ):
            if since is not None and now - since >= duration:
                self._outage_handled = True
                return reason
        return None

    @staticmethod
    def _since(previous: float | None, now: float, active: bool) -> float | None:
        if not active:
            return None
        return now if previous is None else previous

    def set_home(self, pose: dict[str, float]) -> None:
        """Record a new home pose in map coordinates."""
        self.home = pose

    def start(self, reason: str) -> str | None:
        """Start a return if armed and home exists, or report the rejection."""
        if not self.armed:
            return 'Drive is not armed'
        if self.home is None:
            return 'No home pose is set'
        if self.returning:
            return 'Already returning home'
        self.returning = True
        self.reason = reason
        self._pending_home = self.home
        return None

    def take_goal(self) -> dict[str, float] | None:
        """Consume the home target once the navigation lane is idle."""
        target = self._pending_home
        self._pending_home = None
        return target

    def finish(self, reason: str) -> None:
        """End the return and suppress retries during the same outage."""
        self.returning = False
        self.reason = reason
        self._pending_home = None
        self._outage_handled = True

    @property
    def speed_limit(self) -> float:
        """Return the current Nav2 percentage limit."""
        return 50.0 if self.returning else 100.0

    def state(self) -> dict:
        """Build the versioned return-home state message."""
        return {
            'version': 1, 'home': self.home, 'returning': self.returning, 'reason': self.reason,
        }


def main(args: list[str] | None = None) -> None:
    """Start the ROS adapter, keeping pure policy imports usable without ROS."""
    from .return_home_node import run

    run(args)
