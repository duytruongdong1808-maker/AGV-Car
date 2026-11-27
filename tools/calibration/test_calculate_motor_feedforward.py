from __future__ import annotations

import unittest

from calculate_motor_feedforward import analyze_samples


def calibration_rows():
    rows = []
    for wheel_id in range(1, 5):
        threshold = 10 + wheel_id
        direction = 'clockwise' if wheel_id % 2 else 'counterclockwise'
        slope = float(wheel_id)
        for duty in (threshold, threshold + 10, threshold + 20, threshold + 30):
            started = duty > threshold
            revolutions = slope * (duty / 100.0 - threshold / 100.0) * 10.0
            row = {
                'wheel_id': str(wheel_id),
                'motor_direction': direction,
                'duty_percent': str(duty),
                'duration_ms': '10000',
                'encoder_ticks': '',
                'wheel_revolutions': str(revolutions if started else 0.0),
                'ticks_per_revolution': '',
                'battery_voltage_v': '',
                'started': str(started).lower(),
                'notes': '',
            }
            if wheel_id in {1, 2}:
                row['encoder_ticks'] = str(round(revolutions * 100) * (-1 if wheel_id == 2 else 1))
                row['wheel_revolutions'] = ''
                row['ticks_per_revolution'] = '100'
            rows.append(row)
    return rows


class FeedforwardCalibrationTest(unittest.TestCase):
    def test_calculates_deadband_directional_slopes_and_normalized_gains(self):
        result = analyze_samples(calibration_rows())

        self.assertAlmostEqual(result['wheels']['1']['deadband'], 0.11)
        self.assertEqual(result['wheels']['1']['motor_direction'], 'clockwise')
        self.assertAlmostEqual(result['wheels']['1']['slope_rev_s_per_duty'], 1.0)
        effective = [
            wheel['effective_slope_rev_s_per_duty']
            for wheel in result['wheels'].values()
        ]
        self.assertAlmostEqual(result['wheels']['1']['gain'], min(effective) / effective[0])
        self.assertAlmostEqual(max(wheel['gain'] for wheel in result['wheels'].values()), 1.0)

    def test_rejects_missing_wheel_curve(self):
        rows = calibration_rows()
        rows = [row for row in rows if row['wheel_id'] != '4']
        with self.assertRaisesRegex(ValueError, 'wheel 4'):
            analyze_samples(rows)

    def test_rejects_missing_no_start_observation(self):
        rows = calibration_rows()
        rows = [row for row in rows if not (
            row['wheel_id'] == '1' and row['started'] == 'false'
        )]
        with self.assertRaisesRegex(ValueError, 'at least one no-start observation'):
            analyze_samples(rows)

    def test_rejects_inconsistent_motor_direction(self):
        rows = calibration_rows()
        next(row for row in rows if row['wheel_id'] == '1' and row['started'] == 'true')[
            'motor_direction'
        ] = 'counterclockwise'
        with self.assertRaisesRegex(ValueError, 'inconsistent motor_direction'):
            analyze_samples(rows)

    def test_rejects_started_sample_at_or_below_deadband(self):
        rows = calibration_rows()
        target = next(row.copy() for row in rows if row['wheel_id'] == '1')
        target['started'] = 'true'
        target['wheel_revolutions'] = '1'
        target['duty_percent'] = '11'
        target['encoder_ticks'] = ''
        target['ticks_per_revolution'] = ''
        rows.append(target)
        with self.assertRaisesRegex(ValueError, 'at or below its measured deadband'):
            analyze_samples(rows)

    def test_rejects_ambiguous_or_unmeasured_revolutions(self):
        rows = calibration_rows()
        target = next(row for row in rows if row['wheel_id'] == '3')
        target['encoder_ticks'] = '100'
        target['ticks_per_revolution'] = '100'
        with self.assertRaisesRegex(ValueError, 'exactly one of encoder_ticks or wheel_revolutions'):
            analyze_samples(rows)


if __name__ == '__main__':
    unittest.main()
