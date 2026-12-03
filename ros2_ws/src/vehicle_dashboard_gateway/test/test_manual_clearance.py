import math
from types import SimpleNamespace

import pytest

from vehicle_dashboard_gateway.manual_clearance import ManualClearanceGuard, transform_scan_points


@pytest.fixture
def guard():
    return ManualClearanceGuard(0.293, 0.181)


def ready(guard, now=10.0, points=((2.0, 0.0),)):
    assert guard.update_scan(points, now, transform_valid=True)


def test_default_manual_clearance_keeps_the_baseline_floor(guard):
    state = guard.snapshot(10.0)
    assert state['scope'] == 'rviz_manual_only'
    assert state['baseline_m'] == pytest.approx(0.40)
    assert state['maximum_m'] == pytest.approx(0.60)
    assert state['selected_m'] == pytest.approx(0.40)


def test_scan_transform_uses_full_roll_pitch_and_yaw_quaternion():
    pitch = 0.3
    transform = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=0.2, y=-0.1),
        rotation=SimpleNamespace(
            x=0.0, y=math.sin(pitch / 2.0),
            z=0.0, w=math.cos(pitch / 2.0),
        ),
    ))
    point = transform_scan_points(((1.0, 0.0),), transform)[0]
    assert point == pytest.approx((0.2 + math.cos(pitch), -0.1))


@pytest.mark.parametrize('clearance', [0.40, 0.60])
def test_inclusive_manual_clearance_bounds_are_accepted(guard, clearance):
    ready(guard)
    assert guard.set_clearance(
        clearance, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    assert guard.snapshot(10.0)['selected_m'] == pytest.approx(clearance)


@pytest.mark.parametrize('clearance', [0.399, 0.601, True, math.nan, math.inf])
def test_malformed_or_out_of_range_manual_clearance_is_rejected(guard, clearance):
    ready(guard)
    assert guard.set_clearance(
        clearance, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    )
    assert guard.snapshot(10.0)['selected_m'] == pytest.approx(0.40)


@pytest.mark.parametrize(
    'mode, source, owns_lease',
    [('auto', 'rviz', True), ('manual', 'ps4', True), ('manual', 'rviz', False)],
)
def test_clearance_setting_requires_manual_rviz_owner(guard, mode, source, owns_lease):
    ready(guard)
    assert guard.set_clearance(
        0.60, mode=mode, control_source=source, owns_lease=owns_lease, now=10.0,
    )
    assert guard.snapshot(10.0)['selected_m'] == pytest.approx(0.40)


def test_directional_clearance_blocks_obstacle_and_allows_motion_away(guard):
    ready(guard, points=((0.65, 0.0),))
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    assert guard.apply((0.10, 0.0, 0.0), 10.1) == (0.0, 0.0, 0.0)
    assert guard.snapshot(10.1)['blocked']
    assert guard.apply((-0.10, 0.0, 0.0), 10.1) == (-0.10, 0.0, 0.0)


def test_clearance_allows_free_path_and_blocks_turn_sweep(guard):
    ready(guard, points=((2.0, 0.0),))
    assert guard.apply((0.10, 0.0, 0.0), 10.1) == (0.10, 0.0, 0.0)
    ready(guard, now=10.2, points=((0.0, 0.50),))
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.2,
    ) is None
    assert guard.apply((0.0, 0.0, 0.10), 10.3) == (0.0, 0.0, 0.0)


def test_baseline_does_not_add_extra_pure_yaw_clearance(guard):
    ready(guard, points=((0.0, 0.60),))
    assert guard.apply((0.0, 0.0, 0.10), 10.1) == (0.0, 0.0, 0.10)


def test_stale_or_unavailable_scan_and_tf_fail_closed_and_clear_extra_setting(guard):
    ready(guard)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    assert guard.apply((0.1, 0.0, 0.0), 10.501) == (0.0, 0.0, 0.0)
    assert guard.snapshot(10.501)['selected_m'] == pytest.approx(0.40)

    ready(guard, now=11.0)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=11.0,
    ) is None
    assert not guard.update_scan(((1.0, 0.0),), 11.1, transform_valid=False)
    assert guard.apply((0.1, 0.0, 0.0), 11.1) == (0.0, 0.0, 0.0)
    state = guard.snapshot(11.1)
    assert state['selected_m'] == pytest.approx(0.40)
    assert not state['ready']


def test_old_scan_delivered_now_does_not_renew_acquisition_freshness(guard):
    ready(guard, now=9.0)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=9.0,
    ) is None
    assert guard.update_scan(((2.0, 0.0),), 9.4, transform_valid=True)
    state = guard.snapshot(10.0)
    assert not state['ready']
    assert state['selected_m'] == pytest.approx(0.40)
    assert state['blocked']
    assert guard.take_command_reset_required()


def test_fresh_scan_does_not_erase_last_evaluated_block_state(guard):
    ready(guard, points=((0.65, 0.0),))
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    assert guard.apply((0.1, 0.0, 0.0), 10.1) == (0.0, 0.0, 0.0)
    ready(guard, now=10.2, points=((2.0, 0.0),))
    assert guard.snapshot(10.3)['blocked']
    assert guard.apply((0.1, 0.0, 0.0), 10.3) == (0.1, 0.0, 0.0)
    assert not guard.snapshot(10.3)['blocked']


def test_scan_with_no_finite_returns_does_not_count_as_clear(guard):
    assert not guard.update_scan((), 10.0, transform_valid=True)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.1,
    )
    assert not guard.snapshot(10.1)['ready']


def test_stop_or_owner_reset_discards_the_requested_clearance(guard):
    ready(guard)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    guard.reset('operator stop')
    assert guard.snapshot(10.0)['selected_m'] == pytest.approx(0.40)
    assert guard.snapshot(10.0)['reason'] == 'operator stop'
    assert guard.take_command_reset_required()


def test_reset_between_prepare_and_apply_keeps_one_shot_zero_pending(guard):
    ready(guard)
    assert guard.set_clearance(
        0.60, mode='manual', control_source='rviz', owns_lease=True, now=10.0,
    ) is None
    guard.reset('operator ownership lost')
    assert guard.apply((0.1, 0.0, 0.0), 10.1) == (0.0, 0.0, 0.0)
    assert guard.take_command_reset_required()
