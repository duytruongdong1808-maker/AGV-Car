"""Test deterministic USB-only fixtures without device access."""

import json
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest

REPOSITORY = Path(__file__).resolve().parents[2]


def _load_script(name, path):
    spec = spec_from_file_location(name, path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_validator = _load_script(
    'validate_usb_only', REPOSITORY / 'scripts/test/validate_usb_only.py',
)
_sensor_window = _load_script(
    'usb_sensor_window', REPOSITORY / 'scripts/test/usb_sensor_window.py',
)
FIXTURE_SECRET = _validator.FIXTURE_SECRET
_missing_sources = _validator._missing_sources
run_fault_matrix = _validator.run_fault_matrix
run_stationary = _validator.run_stationary
_open_private_output = _sensor_window._open_private_output
sensor_window_parser = _sensor_window._parser
_summary_rates = _sensor_window._summary_rates
_odom_pose_bound_case = _validator._odom_pose_bound_case
_pose_age_is_stale = _sensor_window._pose_age_is_stale
tf_pose_max_age_ms = _sensor_window.TF_POSE_MAX_AGE_MS


def test_stationary_fixture_reports_wire_rates_and_is_disarmed():
    """Exercise the shared ORCU and nested ORCD codecs at expected rates."""
    summary, rows = run_stationary(duration_s=3.0)

    assert summary['pass'] is True
    assert summary['sample_counts']['drive_state']['published_samples'] == 60
    assert summary['sample_counts']['hardware']['published_samples'] == 60
    assert summary['sample_counts']['scan']['published_samples'] == 15
    assert summary['sample_counts']['scan']['published_hz'] == 5.0
    assert summary['lease'] == {
        'owner': 'none',
        'state': 'disarmed',
        'armed': False,
        'motion_enabled': False,
        'auto_locked': False,
    }
    assert summary['nonzero_commands_after_revoke'] == 0
    assert rows[-1] == summary
    assert FIXTURE_SECRET.decode('ascii') not in json.dumps(summary)


@pytest.mark.parametrize(
    ('profile', 'expected'),
    [
        ('latency', 1),
        ('backpressure', 1),
        ('load', 1),
        ('wrap', 1),
        ('reboot', 2),
        ('disconnect-activating', 2),
        ('disconnect-active', 2),
        ('stale-odom', 1),
    ],
)
def test_fault_profiles_are_recorded_and_never_authorize_motion(profile, expected):
    """Qualify deterministic latency, queue, wrap, reboot and loss profiles."""
    duration = 11.0 if profile == 'backpressure' else 3.0
    summary, _rows = run_stationary(duration_s=duration, profile=profile)

    assert summary['pass'] is True
    assert summary['sequence']['usb_epoch'] == expected
    assert summary['lease']['armed'] is False
    assert summary['nonzero_commands_after_revoke'] == 0
    if profile == 'backpressure':
        assert summary['drops']['device_queue'] > 0
    if profile == 'stale-odom':
        assert summary['tf_at_scan_time']['rejected_pose_stale'] > 0
    if profile == 'wrap':
        assert summary['sequence']['wraps'] == 1
    if profile.startswith('disconnect-'):
        assert summary['fault_injections'][0]['injected_monotonic_ns'] > 0
        assert summary['fault_injections'][1]['automatic_goal_replay'] is False


def test_fault_matrix_covers_each_required_c2_case():
    """Run every C2 scenario against its host-side software fixture."""
    summary, rows = run_fault_matrix()

    assert summary['pass'] is True
    assert summary['case_count'] == 20
    assert summary['passed_cases'] == 20
    assert [row['case'] for row in rows[:-1]] == [
        f'{number:02d}' for number in range(1, 21)
    ]
    assert all(row['status'] == 'PASS' for row in rows[:-1])
    assert all(row['source_sha'] for row in rows[:-1])
    assert all(row['platform'] for row in rows[:-1])
    assert all(row['firmware_sha'] == 'NOT RUN (no target firmware)' for row in rows[:-1])
    assert summary['nonzero_commands_after_revoke'] == 0


def test_missing_or_ambiguous_publishers_are_reported():
    """Do not accept a run with missing samples or a duplicate publisher."""
    assert _missing_sources(
        {'scan': 12, 'hardware': 12},
        {'scan': 1, 'hardware': 1},
        {'scan', 'hardware'},
    ) == []
    assert _missing_sources(
        {'scan': 12, 'hardware': 0},
        {'scan': 2, 'hardware': 1},
        {'scan', 'hardware'},
    ) == ['hardware', 'scan']


def test_fixture_rejects_zero_or_short_run_duration():
    """Reject a fixture which stops before the required stationary window."""
    with pytest.raises(ValueError, match='duration'):
        run_stationary(duration_s=0.0)
    with pytest.raises(ValueError, match='duration'):
        run_stationary(duration_s=-1.0)


def test_runbook_window_does_not_claim_physical_or_android_measurements():
    """Keep host-fixture evidence separate from device acceptance."""
    summary, _rows = run_stationary(duration_s=1.0)

    assert 'no ROS graph' in summary['scope']
    assert summary['architecture'] in {'x86_64', 'aarch64', 'arm64', 'AMD64'}
    assert summary['sdk_versions']['termux'] == 'not-present-fixture'
    assert summary['stop_latency_ms'] is None


def test_sensor_window_rate_helper_reports_gaps_and_rates():
    """Summarize subscriber timestamps without changing message stamps."""
    result = _summary_rates(
        {'scan': [1_000_000_000, 1_200_000_000, 1_400_000_000]},
        0.6,
    )

    assert result['scan']['samples'] == 3
    assert result['scan']['observed_hz'] == 5.0
    assert result['scan']['gap_first_ms'] == 200.0
    assert result['scan']['gap_last_ms'] == 200.0


def test_sensor_window_has_no_device_or_network_control_arguments():
    """Keep the H1 observer fixed to local ROS topics."""
    parser = sensor_window_parser()

    with pytest.raises(SystemExit):
        parser.parse_args(['--device', '/dev/ttyACM0'])
    with pytest.raises(SystemExit):
        parser.parse_args(['--host', '192.0.2.1'])


def test_sensor_window_output_refuses_device_nodes():
    """Do not let evidence writes target a serial or block device."""
    with pytest.raises(ValueError, match='device path'):
        _open_private_output(Path('/dev/null'))


def test_pose_age_case_is_bound_to_the_production_monitor_guard():
    """Use the source's 150 ms guard, not an unrelated arithmetic assertion."""
    assert tf_pose_max_age_ms == 150.0
    assert _odom_pose_bound_case() is True
    assert _pose_age_is_stale(149.999) is False
    assert _pose_age_is_stale(150.0) is True
    assert _pose_age_is_stale(float('inf')) is True
