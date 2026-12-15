"""Pure teleoperation watchdog used by the ROS gateway."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field

from .drive_state import DRIVE_STATE_MAX_AGE


DASHBOARD_CMD_TOPIC = '/cmd_vel_dashboard'
ACTIVE_NAVIGATION_STATES = frozenset({
    'planning', 'navigating', 'waiting_for_obstacle', 'verifying_clearance',
    'resuming', 'paused',
})
REQUIRED_ROS_MAX_AGE = {
    # The control timer runs at 20 Hz. A 0.45 s threshold leaves one complete
    # timer interval to publish zero within 0.5 s of the final required input.
    'odom': 0.45,
    'map_to_base': 0.45,
    'controller': 0.45,
}
ROBOT_ROS_MAX_AGE = {
    'odom': REQUIRED_ROS_MAX_AGE['odom'],
    'map_to_base': REQUIRED_ROS_MAX_AGE['map_to_base'],
    'drive_state': DRIVE_STATE_MAX_AGE,
    'scan': 1.5,
}


def unlinked_drive_is_stationary(
    drive_status: dict | None, hardware_status: dict | None,
) -> bool:
    """Confirm a robot with no established drive session is stationary over HTTP."""
    if (
        drive_status is None or drive_status.get('linked') is not False
        or drive_status.get('boot_id', False) is not None
        or drive_status.get('state_age_s', False) is not None
        or hardware_status is None
    ):
        return False
    for name in ('armed', 'motion_enabled', 'auto_locked'):
        value = drive_status.get(name)
        if value is True or value is not None and type(value) is not bool:
            return False
    age = hardware_status.get('age_s')
    status = hardware_status.get('status')
    if type(age) not in (int, float) or not 0.0 <= age <= 0.5 or not isinstance(status, dict):
        return False
    control = status.get('control')
    command = status.get('command')
    odometry = status.get('odometry')
    duty = status.get('motor_duty')
    if (
        status.get('state') not in ('ready', 'diagnostic', 'calibration-locked', 'fault/disconnected')
        or not isinstance(control, dict) or control.get('snapshot_stale') is not False
        or any(control.get(name) is not False for name in (
            'armed', 'motion_enabled', 'auto_locked', 'ps4_active',
        ))
        or not isinstance(command, dict)
        or not isinstance(odometry, dict) or odometry.get('valid') is not True
        or not isinstance(duty, list) or len(duty) != 4
    ):
        return False
    velocities = [sample.get(axis) for sample in (command, odometry) for axis in ('vx', 'vy', 'wz')]
    return all(type(value) in (int, float) and value == 0 for value in [*duty, *velocities])


def lidar_motor_stop_error(
    drive_status: dict | None,
    drive_mode: str,
    mission_state: str,
    exploration_state: str,
    hardware_status: dict | None = None,
) -> str | None:
    """Block LiDAR stop until motion is disarmed and no autonomous work remains."""
    if drive_mode == 'auto' or mission_state in ACTIVE_NAVIGATION_STATES or (
        exploration_state in {'running', 'stopping', 'paused', 'waiting_for_obstacle'}
    ):
        return 'LiDAR Stop is blocked while autonomous motion is active'
    if drive_status is None or not drive_status.get('linked'):
        if unlinked_drive_is_stationary(drive_status, hardware_status):
            return None
        return 'LiDAR Stop needs linked drive status or fresh confirmation the robot is stationary'
    if (
        drive_status.get('armed') or drive_status.get('motion_enabled')
        or drive_status.get('ps4_active')
    ):
        return 'LiDAR Stop is blocked while motion is active; stop and disarm first'
    return None


@dataclass(frozen=True, slots=True)
class RosFreshnessGate:
    """Define the feedback/control inputs required before teleoperation."""

    max_age: dict[str, float] = field(
        default_factory=lambda: dict(REQUIRED_ROS_MAX_AGE)
    )

    def is_fresh(self, source: str, now: float, last_seen: dict[str, float]) -> bool:
        maximum_age = self.max_age.get(source)
        if maximum_age is None:
            return False
        age = now - last_seen.get(source, float('-inf'))
        return age <= maximum_age if source == 'drive_state' else age < maximum_age

    def missing(self, now: float, last_seen: dict[str, float]) -> tuple[str, ...]:
        return tuple(
            source
            for source in self.max_age
            if not self.is_fresh(source, now, last_seen)
        )

    def ready(self, now: float, last_seen: dict[str, float]) -> bool:
        return not self.missing(now, last_seen)


@dataclass(slots=True)
class TransformStampTracker:
    """Reject repeated TF samples so an old buffered transform becomes stale."""

    last_stamp: tuple[int, int] | None = None

    def observe(self, seconds: int, nanoseconds: int) -> bool:
        stamp = (seconds, nanoseconds)
        if stamp == self.last_stamp:
            return False
        self.last_stamp = stamp
        return True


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

    def stop(self, *, force: bool = False) -> None:
        should_publish_zero = force or self.active or self.command != (0.0, 0.0, 0.0)
        self.active = False
        self.command = (0.0, 0.0, 0.0)
        self.zero_pending = self.zero_pending or should_publish_zero

    def poll(self, now: float) -> tuple[float, float, float] | None:
        if self.active and now - self.last_heartbeat >= self.timeout:
            self.stop()
        if self.active:
            return self.command
        if self.zero_pending:
            self.zero_pending = False
            return (0.0, 0.0, 0.0)
        return None


@dataclass(slots=True)
class TeleopSafety:
    """Couple the browser heartbeat watchdog to required ROS freshness."""

    watchdog: TeleopWatchdog = field(default_factory=TeleopWatchdog)
    gate: RosFreshnessGate = field(default_factory=RosFreshnessGate)

    def heartbeat(
        self,
        now: float,
        command: tuple[float, float, float],
        deadman: bool,
        last_seen: dict[str, float],
    ) -> tuple[str, ...]:
        missing = self.gate.missing(now, last_seen)
        if missing:
            self.watchdog.stop()
            return missing
        self.watchdog.heartbeat(now, command, deadman)
        return ()

    def poll(
        self,
        now: float,
        last_seen: dict[str, float],
    ) -> tuple[float, float, float] | None:
        if not self.gate.ready(now, last_seen):
            self.watchdog.stop()
        return self.watchdog.poll(now)
