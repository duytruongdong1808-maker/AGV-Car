import math

from vehicle_dashboard_gateway.frontier import GridSnapshot, is_path_clear
from vehicle_dashboard_gateway.mapping_coverage import MappingCoverage, select_bootstrap_viewpoint


def grid(rows):
    return GridSnapshot(len(rows[0]), len(rows), 0.25, 0., 0., 0., tuple(v for row in rows for v in row))


def test_scan_counts_only_real_unobstructed_ray_cells():
    baseline = grid([[0]*8 for _ in range(5)])
    live = grid([[0]*8, [0]*8, [0, 0, 0, 100, 0, 0, 0, 0], [0]*8, [0]*8])
    coverage = MappingCoverage(baseline)
    assert coverage.observe_scan(live, (0.375, 0.625), [(1.875, 0.625)]) == 2
    result = coverage.select(live, (0.375, 0.625), 0., ())
    assert result.remaining_cells == 38
    assert result.outcome == 'candidate'


def test_isolated_remaining_cells_are_partial_not_complete():
    baseline = grid([[0]*7 for _ in range(5)])
    live = grid([[0, 0, 0, 100, 0, 0, 0] for _ in range(5)])
    coverage = MappingCoverage(baseline)
    for y in range(5):
        coverage.observe_scan(live, (0.375, 0.625), [(0.625, (y + .5)*.25)])
    attempted = [( (x+.5)*.25, (y+.5)*.25) for y in range(5) for x in range(3)]
    result = coverage.select(live, (0.375, 0.625), 0., attempted)
    assert result.outcome == 'partial'
    assert result.remaining_cells > 0


def test_complete_requires_all_baseline_free_cells_observed():
    snapshot = grid([[0]*3 for _ in range(3)])
    coverage = MappingCoverage(snapshot)
    for y in range(3):
        for x in range(3):
            coverage.observe_scan(snapshot, (.375, .375), [((x+.5)*.25, (y+.5)*.25)])
    assert coverage.select(snapshot, (.375, .375), 0., ()).outcome == 'complete'


def test_bootstrap_selects_short_known_free_path_or_stops():
    snapshot = grid([[0]*9 for _ in range(9)])
    robot = (1.125, 1.125)
    result = select_bootstrap_viewpoint(snapshot, robot, 0., robot_yaw=0., start_footprint=(.1, .1))
    assert result.outcome == 'candidate'
    target = (result.viewpoint.x, result.viewpoint.y)
    assert 0 < math.dist(robot, target) <= .5
    assert is_path_clear(snapshot, [robot, target], 0.)
    blocked = grid([[-1]*9 for _ in range(9)])
    result = select_bootstrap_viewpoint(blocked, robot, 0., robot_yaw=0., start_footprint=(.1, .1))
    assert result.outcome in ('blocked', 'unsafe_start')


def test_scan_does_not_observe_past_a_grazed_obstacle():
    baseline = grid([[0]*4 for _ in range(4)])
    live = grid([[0, 100, 0, 0], [0]*4, [0]*4, [0]*4])
    coverage = MappingCoverage(baseline)
    coverage.observe_scan(live, (0.249, 0.249), [(0.74, 0.72)])
    assert 10 in coverage.remaining
