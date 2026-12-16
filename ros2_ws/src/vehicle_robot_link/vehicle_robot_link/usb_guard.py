"""Fail-closed authority state for the Full USB drive bridge."""

from enum import Enum, auto
import math

from .navigation_readiness import DRIVE_MAX_AGE_SECONDS, valid_linked_drive_sample


MOTION_PROOF_MAX_AGE_SECONDS = 0.25


class UsbGuardState(Enum):
    OFFLINE = auto()
    SYNCING = auto()
    DISARMED = auto()
    ARM_PENDING = auto()
    ARMED = auto()
    ACTIVE = auto()
    STOPPING = auto()
    FAULT_LATCHED = auto()


def _fresh_readiness(sample: object, now: float) -> bool:
    """Validate the supervisor's short-lived same-host proof."""
    if (not isinstance(sample, dict) or type(sample.get("version")) is not int
            or sample["version"] != 1):
        return False
    checked_at = sample.get("checked_at")
    if type(checked_at) not in (int, float) or not math.isfinite(checked_at):
        return False
    age = now - checked_at
    return 0.0 <= age <= MOTION_PROOF_MAX_AGE_SECONDS


def valid_motion_readiness(sample: object, *, now: float) -> bool:
    return _fresh_readiness(sample, now) and sample.get("motion_ready") is True


def valid_preparation_readiness(sample: object, *, now: float, for_arm: bool = False) -> bool:
    return (_fresh_readiness(sample, now)
            and sample.get("preparation_ready") is True
            and (not for_arm or sample.get("start_blocker") == ""))


class UsbDriveGuard:
    """Latch loss of drive proof until a fresh status and explicit operator ARM."""

    def __init__(self, *, observe_only: bool, arm_timeout_s: float = 0.25) -> None:
        if not math.isfinite(arm_timeout_s) or not 0.0 < arm_timeout_s <= 0.25:
            raise ValueError("ARM feedback timeout must be within the existing 250 ms bound")
        self.observe_only = bool(observe_only)
        self.arm_timeout_s = arm_timeout_s
        self.state = UsbGuardState.OFFLINE
        self.fault_reason: str | None = None
        self.recovery_ready = False
        self._deadline = -math.inf
        self._auto_requested = False
        self._drive_status: dict | None = None
        self._status_checked_at: float | None = None

    def _fresh_current_status(self, now: float) -> bool:
        status = self._drive_status
        checked_at = self._status_checked_at
        return (
            valid_linked_drive_sample(status)
            and checked_at is not None
            and math.isfinite(now)
            and 0.0 <= now - checked_at
            and status["state_age_s"] + now - checked_at <= DRIVE_MAX_AGE_SECONDS
        )

    def _fault(self, reason: str) -> None:
        if self.state is not UsbGuardState.FAULT_LATCHED:
            self.fault_reason = reason
        self.state = UsbGuardState.FAULT_LATCHED
        self._auto_requested = False
        self.recovery_ready = False

    @staticmethod
    def _proved_disarmed(status: dict | None) -> bool:
        return (
            isinstance(status, dict)
            and valid_linked_drive_sample(status)
            and status["armed"] is False
            and status["motion_enabled"] is False
            and status["auto_locked"] is False
            and status["ps4_active"] is False
        )

    def update(
        self,
        transport_connected: bool,
        transport_ready: bool,
        drive_status: dict | None,
        *,
        now: float,
    ) -> UsbGuardState:
        """Consume one current proof snapshot; missing proof can only close authority."""
        previous = self.state
        fresh = valid_linked_drive_sample(drive_status)
        self._drive_status = drive_status if fresh else None
        self._status_checked_at = now if fresh and math.isfinite(now) else None
        if self.state is UsbGuardState.FAULT_LATCHED:
            self.recovery_ready = self._proved_disarmed(self._drive_status)
            return self.state

        if not transport_connected:
            if previous in {
                UsbGuardState.ARM_PENDING, UsbGuardState.ARMED,
                UsbGuardState.ACTIVE, UsbGuardState.STOPPING,
            }:
                self._fault("usb_transport_lost")
            else:
                self.state = UsbGuardState.OFFLINE
            return self.state
        if not transport_ready or not fresh:
            if previous in {
                UsbGuardState.ARM_PENDING, UsbGuardState.ARMED,
                UsbGuardState.ACTIVE, UsbGuardState.STOPPING,
            }:
                self._fault("drive_state_lost")
            else:
                self.state = UsbGuardState.SYNCING
            return self.state

        status = self._drive_status
        safe_disarmed = self._proved_disarmed(status)
        if self.observe_only and (status["armed"] or status["motion_enabled"]
                                  or status["auto_locked"]):
            self._fault("observe_only_firmware_violation")
            return self.state

        if self.state is UsbGuardState.ARM_PENDING:
            if now >= self._deadline:
                self._fault("arm_feedback_timeout")
            elif status["armed"]:
                self.state = UsbGuardState.ARMED
            return self.state
        if self.state is UsbGuardState.STOPPING:
            if safe_disarmed:
                self.state = UsbGuardState.DISARMED
            elif now >= self._deadline:
                self._fault("stop_feedback_timeout")
            return self.state
        if not status["armed"]:
            if safe_disarmed:
                self.state = UsbGuardState.DISARMED
            else:
                self.state = UsbGuardState.SYNCING
        elif status["motion_enabled"] and status["auto_locked"]:
            self.state = UsbGuardState.ACTIVE
        else:
            self.state = UsbGuardState.ARMED
        return self.state

    def request_arm(self, *, now: float) -> bool:
        """Require a linked, fresh, RViz-owned disarm proof for explicit ARM."""
        if (self.observe_only or not self._fresh_current_status(now)
                or not self._proved_disarmed(self._drive_status)):
            return False
        if self.state is UsbGuardState.FAULT_LATCHED:
            if not self.recovery_ready:
                return False
            self.fault_reason = None
            self.recovery_ready = False
            self.state = UsbGuardState.DISARMED
        if self.state is not UsbGuardState.DISARMED:
            return False
        if self._drive_status["control_source"] != "rviz":
            return False
        self._deadline = now + self.arm_timeout_s
        self._auto_requested = False
        self.state = UsbGuardState.ARM_PENDING
        return True

    def request_auto(self, enabled: bool, *, now: float) -> bool:
        """Allow Auto only after the fresh firmware ARM report."""
        if not enabled:
            self._auto_requested = False
            return True
        if (self.observe_only or self.state not in (UsbGuardState.ARMED, UsbGuardState.ACTIVE)
                or not self._fresh_current_status(now)
                or not self._drive_status or self._drive_status["armed"] is not True
                or self._drive_status["control_source"] != "rviz"):
            return False
        self._auto_requested = True
        return True

    def request_source(self, source: str, *, now: float) -> bool:
        """Keep source changes explicit and restricted to a proved disarmed state."""
        return (
            not self.observe_only and source in ("rviz", "ps4")
            and self.state is UsbGuardState.DISARMED
            and self._fresh_current_status(now)
            and self._proved_disarmed(self._drive_status)
        )

    def revoke(self, reason: str) -> None:
        self._fault(reason)

    def request_stop(self, *, now: float) -> bool:
        """Revoke local Auto and wait for new firmware disarm proof."""
        self._auto_requested = False
        if self.state in (UsbGuardState.ARM_PENDING, UsbGuardState.ARMED, UsbGuardState.ACTIVE):
            self._deadline = now + 1.0
            self.state = UsbGuardState.STOPPING
            return True
        return False

    def allow_velocity(
        self, twist, drive_status: dict | None, *, now: float,
        navigation_ready: bool = False,
    ) -> bool:
        """Only pass finite nonzero motion with current RViz Auto proof."""
        try:
            values = tuple(twist)
            if len(values) != 3 or not all(
                type(value) in (int, float) and math.isfinite(value) for value in values
            ):
                return False
        except (TypeError, ValueError, OverflowError):
            return False
        if all(value == 0.0 for value in values):
            return True
        return (
            not self.observe_only
            and self.state is UsbGuardState.ACTIVE
            and self._auto_requested
            and valid_linked_drive_sample(drive_status)
            and self._status_checked_at is not None
            and 0.0 <= now - self._status_checked_at
            and drive_status["state_age_s"] + (now - self._status_checked_at)
                <= DRIVE_MAX_AGE_SECONDS
            and type(drive_status["lease_age_ms"]) is int
            and drive_status["lease_age_ms"] <= 200
            and drive_status["armed"] is True
            and drive_status["motion_enabled"] is True
            and drive_status["auto_locked"] is True
            and drive_status["control_source"] == "rviz"
            and drive_status["ps4_active"] is False
            and navigation_ready is True
        )
