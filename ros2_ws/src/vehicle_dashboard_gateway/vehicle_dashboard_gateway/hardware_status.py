"""Cache robot hardware telemetry and name timestamped map exports."""

from datetime import datetime
import json
import math
from pathlib import Path


class HardwareStatusCache:
    def __init__(self) -> None:
        self._sample: tuple[float, float, dict] | None = None

    def update(self, data: str, now: float) -> bool:
        try:
            sample = json.loads(data)
        except (ValueError, RecursionError):
            return False
        if (
            not isinstance(sample, dict)
            or type(sample.get('version')) is not int
            or sample['version'] != 1
            or not isinstance(sample.get('status'), dict)
        ):
            return False
        age = sample.get('age_s')
        if type(age) not in (int, float) or age < 0:
            return False
        try:
            age = float(age)
        except OverflowError:
            return False
        if not math.isfinite(age):
            return False
        self._sample = (now, age, sample['status'])
        return True

    def message(self, now: float) -> dict:
        payload = None
        if self._sample is not None:
            received, age, status = self._sample
            elapsed = now - received
            if elapsed < 1.5:
                payload = {'age_s': age + elapsed, 'status': status}
        return {'type': 'hardware_status', 'payload': payload}


def map_base_path(directory: str, now: datetime) -> str:
    return str(Path(directory).expanduser() / now.strftime('map-%Y%m%d-%H%M%S'))
