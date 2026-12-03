"""Fail-closed Manual RViz obstacle clearance gate."""

from __future__ import annotations

import math
from threading import Lock
from typing import Iterable, Sequence


BASELINE_CLEARANCE_M = 0.40
MAX_MANUAL_CLEARANCE_M = 0.60
SCAN_FRESHNESS_S = 0.50
SIDE_MARGIN_M = 0.03
STOP_BASE_M = 0.30
REACTION_S = 0.60
TRANSLATION_THRESHOLD_MPS = 0.005
ROTATION_THRESHOLD_RADPS = 0.02
ZERO_TWIST = (0.0, 0.0, 0.0)


def transform_scan_points(
    points: Iterable[Sequence[float]],
    transform: object,
) -> tuple[tuple[float, float], ...]:
    """Transform planar LaserScan points with the full timestamped 3-D TF."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    tx, ty = float(translation.x), float(translation.y)
    qx, qy, qz, qw = (
        float(rotation.x), float(rotation.y), float(rotation.z), float(rotation.w),
    )
    values = (tx, ty, qx, qy, qz, qw)
    norm = math.sqrt(sum(value * value for value in (qx, qy, qz, qw)))
    if not all(math.isfinite(value) for value in values) or norm <= 1e-12:
        raise ValueError('LiDAR transform must be finite with a valid quaternion')
    qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    output = []
    for point in points:
        try:
            x, y = (float(point[0]), float(point[1]))
        except (IndexError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError('scan point must contain finite x and y') from exc
        transformed = (tx + r00 * x + r01 * y, ty + r10 * x + r11 * y)
        if not all(math.isfinite(value) for value in transformed):
            raise ValueError('transformed scan point must be finite')
        output.append(transformed)
    return tuple(output)


class ManualClearanceGuard:
    """Gate RViz Manual commands using timestamped points in base_footprint."""

    def __init__(self, half_length_m: float, half_width_m: float) -> None:
        dimensions = (half_length_m, half_width_m)
        if not all(math.isfinite(value) and value > 0.0 for value in dimensions):
            raise ValueError('manual clearance footprint dimensions must be positive and finite')
        self._half_length_m, self._half_width_m = dimensions
        self._lock = Lock()
        self._clearance_m = BASELINE_CLEARANCE_M
        self._points: tuple[tuple[float, float], ...] | None = None
        self._scan_at: float | None = None
        self._blocked = False
        self._reason = 'onboard baseline guard active'
        self._needs_command_reset = False

    def update_scan(
        self,
        points: Iterable[Sequence[float]] | None,
        received_at: float,
        *,
        transform_valid: bool,
    ) -> bool:
        """Cache nonempty finite points already transformed at the scan stamp."""
        if not transform_valid:
            self.invalidate_scan('LiDAR-to-base_footprint TF unavailable')
            return False
        if not math.isfinite(received_at) or points is None:
            self.invalidate_scan('scan unavailable')
            return False
        try:
            converted = tuple((float(point[0]), float(point[1])) for point in points)
        except (IndexError, TypeError, ValueError, OverflowError):
            self.invalidate_scan('scan points are malformed')
            return False
        if not converted or any(not all(math.isfinite(value) for value in point)
                                for point in converted):
            self.invalidate_scan('scan has no usable finite points')
            return False
        with self._lock:
            self._points = converted
            self._scan_at = received_at
        return True

    def invalidate_scan(self, reason: str) -> None:
        """Drop required scan data and restore the conservative baseline value."""
        with self._lock:
            extra_was_active = self._clearance_m > BASELINE_CLEARANCE_M
            self._points = None
            self._scan_at = None
            self._clearance_m = BASELINE_CLEARANCE_M
            if extra_was_active:
                self._blocked = True
                self._reason = 'supplemental clearance reset: ' + reason
                self._needs_command_reset = True
            else:
                self._reason = reason

    def set_clearance(
        self,
        clearance_m: object,
        *,
        mode: str,
        control_source: str,
        owns_lease: bool,
        now: float,
    ) -> str | None:
        """Select an in-range minimum clearance for the current RViz owner."""
        if isinstance(clearance_m, bool) or not isinstance(clearance_m, (int, float)):
            return 'manual clearance must be between 0.40 and 0.60 m'
        try:
            clearance = float(clearance_m)
        except (OverflowError, ValueError):
            return 'manual clearance must be between 0.40 and 0.60 m'
        if (not math.isfinite(clearance)
                or not BASELINE_CLEARANCE_M <= clearance <= MAX_MANUAL_CLEARANCE_M):
            return 'manual clearance must be between 0.40 and 0.60 m'
        if not owns_lease:
            return 'exclusive operator lease is required to change manual clearance'
        if mode != 'manual' or control_source != 'rviz':
            return 'manual clearance is available only for the RViz Manual source'
        with self._lock:
            if not self._scan_fresh_locked(now):
                self._expire_extra_locked('fresh scan and base_footprint TF are required')
                self._reason = 'fresh scan and base_footprint TF are required'
                return self._reason
            self._clearance_m = clearance
            self._blocked = False
            self._reason = 'manual clearance set'
        return None

    def apply(self, command: Sequence[float], now: float) -> tuple[float, float, float]:
        """Return zero when scan/TF are stale or the command enters clearance."""
        try:
            vx, vy, wz = (float(command[0]), float(command[1]), float(command[2]))
        except (IndexError, TypeError, ValueError, OverflowError):
            self.reset('invalid teleoperation command')
            return ZERO_TWIST
        if not all(math.isfinite(value) for value in (vx, vy, wz)):
            self.reset('invalid teleoperation command')
            return ZERO_TWIST
        with self._lock:
            if self._needs_command_reset:
                return ZERO_TWIST
            if self._clearance_m <= BASELINE_CLEARANCE_M:
                if any((vx, vy, wz)):
                    self._blocked = False
                    self._reason = 'supplemental gate inactive; onboard baseline guard remains'
                return (vx, vy, wz)
            if not self._scan_fresh_locked(now):
                self._expire_extra_locked('scan or base_footprint TF is stale')
                return ZERO_TWIST
            if any((vx, vy, wz)) and self._blocks_locked(vx, vy, wz):
                self._blocked = True
                self._reason = 'obstacle is inside the selected Manual clearance'
                return ZERO_TWIST
            self._blocked = False
            self._reason = 'fresh scan and TF; command clear'
            return (vx, vy, wz)

    def reset(self, reason: str) -> None:
        """Clear the owner-selected distance without disabling baseline safety."""
        with self._lock:
            extra_was_active = self._clearance_m > BASELINE_CLEARANCE_M
            self._clearance_m = BASELINE_CLEARANCE_M
            self._blocked = False
            self._reason = reason
            self._needs_command_reset = self._needs_command_reset or extra_was_active

    def take_command_reset_required(self) -> bool:
        """Consume the one-shot signal to clear TeleopSafety's cached command."""
        with self._lock:
            required = self._needs_command_reset
            self._needs_command_reset = False
            return required

    def snapshot(self, now: float) -> dict[str, object]:
        with self._lock:
            ready = self._scan_fresh_locked(now)
            if self._clearance_m > BASELINE_CLEARANCE_M and not ready:
                self._expire_extra_locked('scan or base_footprint TF is stale')
            age = None if self._scan_at is None else max(0.0, now - self._scan_at)
            return {
                'scope': 'rviz_manual_only',
                'baseline_m': BASELINE_CLEARANCE_M,
                'maximum_m': MAX_MANUAL_CLEARANCE_M,
                'selected_m': self._clearance_m,
                'supplemental_active': self._clearance_m > BASELINE_CLEARANCE_M,
                'ready': ready,
                'blocked': self._blocked,
                'reason': self._reason,
                'scan_age_s': age,
            }

    def _scan_fresh_locked(self, now: float) -> bool:
        if (self._points is None or self._scan_at is None or not math.isfinite(now)):
            return False
        age = now - self._scan_at
        return 0.0 <= age <= SCAN_FRESHNESS_S

    def _expire_extra_locked(self, reason: str) -> None:
        if self._clearance_m <= BASELINE_CLEARANCE_M:
            return
        self._clearance_m = BASELINE_CLEARANCE_M
        self._blocked = True
        self._reason = 'supplemental clearance reset: ' + reason
        self._needs_command_reset = True

    def _blocks_locked(self, vx: float, vy: float, wz: float) -> bool:
        speed = math.hypot(vx, vy)
        translating = speed > TRANSLATION_THRESHOLD_MPS
        rotating = abs(wz) > ROTATION_THRESHOLD_RADPS
        if not translating and not rotating:
            return False
        extra_m = max(0.0, self._clearance_m - BASELINE_CLEARANCE_M)
        clearance = max(
            BASELINE_CLEARANCE_M, STOP_BASE_M + speed * REACTION_S, self._clearance_m,
        )
        ux = vx / speed if translating else 0.0
        uy = vy / speed if translating else 0.0
        along_extent = (
            self._half_length_m * abs(ux) + self._half_width_m * abs(uy)
        )
        across_extent = (
            self._half_length_m * abs(uy) + self._half_width_m * abs(ux)
        )
        sweep = math.hypot(self._half_length_m, self._half_width_m)
        sweep += SIDE_MARGIN_M + extra_m
        for px, py in self._points or ():
            if translating:
                along = px * ux + py * uy
                across = abs(px * uy - py * ux)
                if (along > 0.0 and along - along_extent < clearance
                        and across < across_extent + SIDE_MARGIN_M):
                    return True
            if rotating and math.hypot(px, py) < sweep:
                return True
        return False
