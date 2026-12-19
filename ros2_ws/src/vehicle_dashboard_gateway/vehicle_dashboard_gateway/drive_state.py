"""Cache the latest versioned robot drive state for the dashboard."""

import json
import math


DRIVE_STATE_MAX_AGE = 1.0
RETURN_HOME_STATE_MAX_AGE = 1.5
DRIVE_STATE_FIELDS = {
    'version', 'linked', 'armed', 'motion_enabled', 'lease_age_ms', 'stop_reason', 'rtt_ms_p95', 'loss',
    'state_age_s', 'boot_id', 'auto_locked', 'control_source', 'ps4_receiver_ready',
    'ps4_connected', 'ps4_active',
}


class DriveStateCache:
    """Track receipt time and validate drive state before exposing it."""

    def __init__(self) -> None:
        """Initialize an empty cache."""
        self._sample: tuple[float, dict] | None = None
        self._home: dict | None = None
        self._returning = False
        self._home_sample_at = -math.inf

    def update(self, data: str, now: float) -> bool:
        """Record a complete v3 message and report whether it is valid."""
        try:
            sample = json.loads(data)
            if (
                not isinstance(sample, dict)
                or sample.keys() != DRIVE_STATE_FIELDS
                or type(sample.get('version')) is not int
                or sample['version'] != 3
                or type(sample['linked']) is not bool
                or type(sample['armed']) is not bool
                or type(sample['motion_enabled']) is not bool
                or type(sample['auto_locked']) is not bool
                or sample['control_source'] not in {'unavailable', 'rviz', 'ps4'}
                or not isinstance(sample['stop_reason'], str)
                or type(sample['loss']) not in (int, float)
                or not 0 <= sample['loss'] <= 1
            ):
                return False
            for name in ('ps4_receiver_ready', 'ps4_connected', 'ps4_active'):
                if sample[name] is not None and type(sample[name]) is not bool:
                    return False
            for name in ('boot_id', 'lease_age_ms'):
                value = sample[name]
                if value is not None and (type(value) is not int or not 0 <= value <= 0xffffffff):
                    return False
            for name in ('rtt_ms_p95', 'state_age_s'):
                value = sample[name]
                if value is not None and (
                    type(value) not in (int, float) or not math.isfinite(value) or value < 0
                ):
                    return False
        except (OverflowError, RecursionError, ValueError):
            return False
        self._sample = (now, sample)
        return True

    def update_return_home(self, data: str, now: float) -> bool:
        """Record the supervisor's versioned home pose and return status."""
        try:
            sample = json.loads(data)
            if (not isinstance(sample, dict)
                    or sample.keys() != {'version', 'returning', 'home', 'reason'}
                    or type(sample['version']) is not int or sample['version'] != 1
                    or type(sample['returning']) is not bool
                    or (sample['reason'] is not None and not isinstance(sample['reason'], str))):
                return False
            home = sample['home']
            if home is not None and (
                not isinstance(home, dict) or home.keys() != {'x', 'y', 'yaw'}
                or not all(type(value) in (int, float) and math.isfinite(value)
                           for value in home.values())
            ):
                return False
        except (OverflowError, RecursionError, ValueError):
            return False
        self._home = home
        self._returning = sample['returning']
        self._home_sample_at = now
        return True

    @property
    def linked(self) -> bool:
        """Return the last reported link flag."""
        return self._sample is not None and self._sample[1]['linked']

    def _fresh_sample(self, now: float) -> dict | None:
        if self._sample is not None:
            received, sample = self._sample
            if now - received <= DRIVE_STATE_MAX_AGE:
                return sample
        return None

    def armed(self, now: float) -> bool:
        """Report a fresh armed status for the LiDAR keepalive."""
        sample = self._fresh_sample(now)
        return sample is not None and sample['armed']

    def ps4_in_control(self, now: float) -> bool:
        """Keep a Wi-Fi LiDAR run alive only with fresh PS4 handoff feedback."""
        sample = self._fresh_sample(now)
        return (
            sample is not None and sample['linked'] and sample['control_source'] == 'ps4'
            and sample['ps4_receiver_ready'] is True and sample['ps4_connected'] is True
            and sample['state_age_s'] is not None
            and sample['state_age_s'] + (now - self._sample[0]) <= DRIVE_STATE_MAX_AGE
        )

    def returning_home(self, now: float) -> bool:
        """Report whether the live supervisor is returning home."""
        return self._returning and now - self._home_sample_at <= RETURN_HOME_STATE_MAX_AGE

    def message(self, now: float) -> dict:
        """Return the dashboard message with an expiry of one second."""
        sample = self._fresh_sample(now)
        home = (
            self._home if now - self._home_sample_at <= RETURN_HOME_STATE_MAX_AGE else None
        )
        payload = None if sample is None else dict(
            sample, returning_home=self.returning_home(now), home=home,
        )
        return {'type': 'drive_state', 'payload': payload}
