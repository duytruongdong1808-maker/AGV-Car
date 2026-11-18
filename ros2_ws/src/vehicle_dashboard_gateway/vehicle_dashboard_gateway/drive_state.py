"""Cache the latest versioned robot drive state for the dashboard."""

import json
import math


DRIVE_STATE_MAX_AGE = 1.0
DRIVE_STATE_FIELDS = {
    'version', 'linked', 'armed', 'lease_age_ms', 'stop_reason', 'rtt_ms_p95', 'loss',
    'state_age_s', 'boot_id',
}


class DriveStateCache:
    """Track receipt time and validate drive state before exposing it."""

    def __init__(self) -> None:
        """Initialize an empty cache."""
        self._sample: tuple[float, dict] | None = None

    def update(self, data: str, now: float) -> bool:
        """Record a complete v1 message and report whether it is valid."""
        try:
            sample = json.loads(data)
            if (
                not isinstance(sample, dict)
                or sample.keys() != DRIVE_STATE_FIELDS
                or type(sample.get('version')) is not int
                or sample['version'] != 1
                or type(sample['linked']) is not bool
                or type(sample['armed']) is not bool
                or not isinstance(sample['stop_reason'], str)
                or type(sample['loss']) not in (int, float)
                or not 0 <= sample['loss'] <= 1
            ):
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

    @property
    def linked(self) -> bool:
        """Return the last reported link flag."""
        return self._sample is not None and self._sample[1]['linked']

    def message(self, now: float) -> dict:
        """Return the dashboard message with an expiry of one second."""
        payload = None
        if self._sample is not None:
            received, sample = self._sample
            if now - received <= DRIVE_STATE_MAX_AGE:
                payload = dict(sample, returning_home=False, home=None)
        return {'type': 'drive_state', 'payload': payload}
