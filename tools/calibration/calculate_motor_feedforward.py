#!/usr/bin/env python3
"""Fit disabled-until-validated motor feedforward values from a measured CSV."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any, Iterable, Mapping


REQUIRED_COLUMNS = {
    'wheel_id', 'motor_direction', 'duty_percent', 'duration_ms', 'encoder_ticks',
    'wheel_revolutions', 'ticks_per_revolution', 'battery_voltage_v', 'started', 'notes',
}


def _number(value: Any, name: str, *, optional: bool = False) -> float | None:
    if value is None or str(value).strip() == '':
        if optional:
            return None
        raise ValueError(f'{name} is required')
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f'{name} must be numeric') from error
    if not math.isfinite(result):
        raise ValueError(f'{name} must be finite')
    return result


def _started(value: Any) -> bool:
    normalized = str(value).strip().lower()
    if normalized not in {'true', 'false'}:
        raise ValueError('started must be true or false')
    return normalized == 'true'


def _fit_wheel(rows: list[dict[str, Any]], wheel_id: int) -> dict[str, Any]:
    if not rows:
        raise ValueError(f'wheel {wheel_id} has no measurement rows')
    directions = {row['motor_direction'] for row in rows}
    if len(directions) != 1:
        raise ValueError(f'wheel {wheel_id} has inconsistent motor_direction observations')
    direction = next(iter(directions))
    stopped = [row['duty'] for row in rows if not row['started']]
    if not stopped:
        raise ValueError(f'wheel {wheel_id} needs at least one no-start observation')
    deadband = max(stopped) / 100.0
    started_rows = [row for row in rows if row['started']]
    if any(row['duty'] <= max(stopped) for row in started_rows):
        raise ValueError(f'wheel {wheel_id} started at or below its measured deadband')
    if len(started_rows) < 2:
        raise ValueError(f'wheel {wheel_id} needs at least two started samples above deadband')

    numerator = 0.0
    denominator = 0.0
    for row in started_rows:
        duty_delta = row['duty'] / 100.0 - deadband
        numerator += duty_delta * row['rev_per_sec']
        denominator += duty_delta * duty_delta
    if denominator <= 0.0 or numerator <= 0.0:
        raise ValueError(f'wheel {wheel_id} does not contain a positive speed curve')
    slope = numerator / denominator
    return {
        'motor_direction': direction,
        'deadband': deadband,
        'slope_rev_s_per_duty': slope,
        'effective_slope_rev_s_per_duty': slope * (1.0 - deadband),
        'samples': len(rows),
    }


def analyze_samples(samples: Iterable[Mapping[str, Any]]) -> dict[str, Any]:
    """Validate raw observations and calculate a candidate common feedforward.

    Encoder ticks are converted only when the measured ticks-per-wheel-turn is
    supplied. M1/M2 may use visually counted wheel revolutions instead.
    """
    grouped: dict[int, list[dict[str, Any]]] = {wheel: [] for wheel in range(1, 5)}
    voltages: list[float] = []
    count = 0
    for line, sample in enumerate(samples, start=2):
        missing = REQUIRED_COLUMNS - sample.keys()
        if missing:
            raise ValueError(f'row {line} missing column(s): {", ".join(sorted(missing))}')
        try:
            wheel_raw = _number(sample['wheel_id'], 'wheel_id')
            if wheel_raw != int(wheel_raw) or int(wheel_raw) not in range(1, 5):
                raise ValueError('wheel_id must be an integer from 1 to 4')
            wheel = int(wheel_raw)
            direction = str(sample['motor_direction']).strip().lower()
            if direction not in {'clockwise', 'counterclockwise'}:
                raise ValueError('motor_direction must be clockwise or counterclockwise')
            duty = _number(sample['duty_percent'], 'duty_percent')
            if not 0.0 <= duty <= 100.0:
                raise ValueError('duty_percent must be in [0, 100]')
            duration_ms = _number(sample['duration_ms'], 'duration_ms')
            if duration_ms <= 0.0:
                raise ValueError('duration_ms must be positive')
            ticks = _number(sample['encoder_ticks'], 'encoder_ticks', optional=True)
            revolutions = _number(sample['wheel_revolutions'], 'wheel_revolutions', optional=True)
            ticks_per_revolution = _number(
                sample['ticks_per_revolution'], 'ticks_per_revolution', optional=True
            )
            if (ticks is None) == (revolutions is None):
                raise ValueError('provide exactly one of encoder_ticks or wheel_revolutions')
            if ticks is not None:
                if ticks != int(ticks):
                    raise ValueError('encoder_ticks must be an integer')
                if ticks_per_revolution is None or ticks_per_revolution <= 0.0:
                    raise ValueError('encoder samples require measured positive ticks_per_revolution')
                revolutions = abs(ticks) / ticks_per_revolution
            if revolutions is None or revolutions < 0.0:
                raise ValueError('wheel_revolutions must be nonnegative')
            started = _started(sample['started'])
            if not started and revolutions != 0.0:
                raise ValueError('a no-start sample must have zero encoder ticks/revolutions')
            if started and revolutions <= 0.0:
                raise ValueError('a started sample must have positive encoder ticks/revolutions')
            voltage = _number(sample['battery_voltage_v'], 'battery_voltage_v', optional=True)
            if voltage is not None:
                if voltage <= 0.0:
                    raise ValueError('battery_voltage_v must be positive when recorded')
                voltages.append(voltage)
            grouped[wheel].append({
                'duty': duty,
                'rev_per_sec': revolutions / (duration_ms / 1000.0),
                'started': started,
                'motor_direction': direction,
            })
            count += 1
        except (ValueError, TypeError) as error:
            raise ValueError(f'row {line}: {error}') from error

    if count == 0:
        raise ValueError('CSV contains no measurement rows')

    fits: dict[str, dict[str, Any]] = {}
    effective_slopes: list[float] = []
    for wheel in range(1, 5):
        fit = _fit_wheel(grouped[wheel], wheel)
        effective = fit['effective_slope_rev_s_per_duty']
        effective_slopes.append(effective)
        fits[str(wheel)] = {**fit, 'gain': 0.0}

    slowest = min(effective_slopes)
    for fit, slope in zip(fits.values(), effective_slopes):
        fit['gain'] = slowest / slope

    result: dict[str, Any] = {
        'measurement_rows': count,
        'battery_voltage_range_v': (
            {'min': min(voltages), 'max': max(voltages)} if voltages else None
        ),
        'model': 'rev_per_second = slope * (duty_fraction - deadband)',
        'measurement_direction_note': 'wheel-test PULSE applies each wheel profile direction; reverse-motion response is not measured by this sweep',
        'gain_rule': 'min(effective_slope) / wheel_effective_slope',
        'feedforward_enable_recommendation': 'keep disabled until reviewed and validated on the robot',
        'wheels': fits,
    }
    return result


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline='', encoding='utf-8-sig') as source:
        reader = csv.DictReader(source)
        if reader.fieldnames is None:
            raise ValueError('CSV has no header')
        missing = REQUIRED_COLUMNS - set(reader.fieldnames)
        if missing:
            raise ValueError(f'CSV header missing column(s): {", ".join(sorted(missing))}')
        return list(reader)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file', type=Path, help='measured wheel sweep CSV')
    args = parser.parse_args()
    try:
        result = analyze_samples(read_csv(args.csv_file))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
