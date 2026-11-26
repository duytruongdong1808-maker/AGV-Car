import math

import pytest

from vehicle_dashboard_gateway.frontier import _line_is_clear
from vehicle_dashboard_gateway.frontier import GridSnapshot
from vehicle_dashboard_gateway.frontier import is_path_clear
from vehicle_dashboard_gateway.frontier import is_valid_viewpoint, select_viewpoint


def doorway_grid(*, width_extra=0, origin_x=0.0, origin_y=0.0, origin_yaw=0.0):
    width = 10 + width_extra
    rows = [[100] * width for _ in range(7)]
    for y in range(1, 6):
        for x in range(1, 6):
            rows[y][x] = 0
        rows[y][6] = 0 if y == 3 else 100
        for x in range(7, 9):
            rows[y][x] = -1
    return GridSnapshot(
        width=width,
        height=7,
        resolution=0.25,
        origin_x=origin_x,
        origin_y=origin_y,
        origin_yaw=origin_yaw,
        cells=tuple(cell for row in rows for cell in row),
    )


def cell_center(grid, x, y):
    local_x = (x + 0.5) * grid.resolution
    local_y = (y + 0.5) * grid.resolution
    cosine, sine = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    return (
        grid.origin_x + cosine * local_x - sine * local_y,
        grid.origin_y + sine * local_x + cosine * local_y,
    )


def test_known_viewpoint_can_observe_doorway():
    grid = doorway_grid()
    result = select_viewpoint(grid, cell_center(grid, 3, 3), 0.1, ())

    assert result.outcome == 'candidate'
    assert result.viewpoint is not None
    doorway = cell_center(grid, 6, 3)
    start = cell_center(grid, 3, 3)
    assert math.dist((result.viewpoint.x, result.viewpoint.y), start) > 0.25
    assert math.dist((result.viewpoint.x, result.viewpoint.y), doorway) <= 1.2
    assert result.viewpoint.yaw == pytest.approx(math.atan2(
        doorway[1] - result.viewpoint.y,
        doorway[0] - result.viewpoint.x,
    ))
    assert is_valid_viewpoint(grid, (result.viewpoint.x, result.viewpoint.y), 0.1)
    assert result.remaining_frontiers == 1


def test_reports_distinct_reachable_frontier_clusters():
    width, height, resolution = 12, 8, 0.25
    rows = [[100] * width for _ in range(height)]
    for y in range(1, 7):
        for x in range(1, 11):
            rows[y][x] = 0
    rows[3][5] = -1
    rows[3][9] = -1
    grid = GridSnapshot(
        width, height, resolution, 0.0, 0.0, 0.0,
        tuple(cell for row in rows for cell in row),
    )

    result = select_viewpoint(grid, cell_center(grid, 2, 3), 0.1, ())

    assert result.outcome == 'candidate'
    assert result.remaining_frontiers == 2


def test_island_and_narrow_gap_are_unreachable():
    width, height, resolution = 12, 9, 0.2
    rows = [[100] * width for _ in range(height)]
    for y in range(1, 8):
        for x in range(1, 5):
            rows[y][x] = 0
        for x in range(5, 8):
            rows[y][x] = 0 if y == 4 else 100
        for x in range(8, 11):
            rows[y][x] = 0
        rows[y][11] = -1
    grid = GridSnapshot(
        width, height, resolution, 0.0, 0.0, 0.0,
        tuple(cell for row in rows for cell in row),
    )
    robot = ((2 + 0.5) * resolution, (4 + 0.5) * resolution)

    result = select_viewpoint(grid, robot, 0.15, ())

    assert result.outcome == 'blocked'
    assert result.viewpoint is None
    assert result.remaining_frontiers == 0
    assert not is_valid_viewpoint(
        grid, ((6 + 0.5) * resolution, (4 + 0.5) * resolution), 0.15,
    )


def test_rotated_and_shifted_grid_keeps_world_coordinates():
    source = doorway_grid()
    angle = math.pi / 2.0
    shifted = doorway_grid(origin_x=10.0, origin_y=-3.0, origin_yaw=angle)
    source_result = select_viewpoint(source, cell_center(source, 3, 3), 0.1, ())
    shifted_robot = cell_center(shifted, 3, 3)
    shifted_result = select_viewpoint(shifted, shifted_robot, 0.1, ())

    assert source_result.outcome == shifted_result.outcome == 'candidate'
    assert source_result.viewpoint is not None and shifted_result.viewpoint is not None
    source_column = math.floor(source_result.viewpoint.x / source.resolution)
    source_row = math.floor(source_result.viewpoint.y / source.resolution)
    expected_xy = cell_center(shifted, source_column, source_row)
    assert (shifted_result.viewpoint.x, shifted_result.viewpoint.y) == pytest.approx(expected_xy)
    assert shifted_result.viewpoint.yaw == pytest.approx(source_result.viewpoint.yaw + angle)
    assert shifted_result.viewpoint.x != pytest.approx(source_result.viewpoint.x)


def test_attempted_viewpoints_are_not_repeated_after_resize():
    grid = doorway_grid()
    first = select_viewpoint(grid, cell_center(grid, 3, 3), 0.1, ())
    assert first.viewpoint is not None
    resized = doorway_grid(width_extra=4)

    second = select_viewpoint(
        resized,
        cell_center(resized, 3, 3),
        0.1,
        ((first.viewpoint.x, first.viewpoint.y),),
    )

    assert second.outcome == 'candidate'
    assert second.viewpoint is not None
    assert math.dist(
        (second.viewpoint.x, second.viewpoint.y),
        (first.viewpoint.x, first.viewpoint.y),
    ) >= 0.25


def test_invalid_or_unsafe_start_is_not_completion():
    valid = doorway_grid()
    invalid = [
        GridSnapshot(0, 7, 0.25, 0.0, 0.0, 0.0, ()),
        GridSnapshot(10, 7, 0.25, 0.0, 0.0, 0.0, (0,)),
        GridSnapshot(10, 7, math.nan, 0.0, 0.0, 0.0, valid.cells),
    ]
    for grid in invalid:
        assert select_viewpoint(grid, (0.875, 0.875), 0.1, ()).outcome == 'invalid_map'
    assert select_viewpoint(valid, (math.inf, 0.0), 0.1, ()).outcome == 'invalid_map'
    assert select_viewpoint(valid, (-1.0, -1.0), 0.1, ()).outcome == 'unsafe_start'

    doorway_frontier = cell_center(valid, 6, 3)
    attempted = tuple(
        cell_center(valid, x, y)
        for y in range(valid.height)
        for x in range(valid.width)
        if valid.cells[y * valid.width + x] == 0
    )
    result = select_viewpoint(valid, cell_center(valid, 3, 3), 0.1, attempted)

    assert doorway_frontier is not None
    assert result.outcome == 'blocked'
    assert result.viewpoint is None


def test_fully_known_map_without_frontiers_is_complete_not_unsafe():
    grid = GridSnapshot(
        width=6,
        height=6,
        resolution=0.25,
        origin_x=0.0,
        origin_y=0.0,
        origin_yaw=0.0,
        cells=(0,) * 36,
    )

    result = select_viewpoint(grid, cell_center(grid, 2, 2), 0.1, ())

    assert result.outcome == 'no_frontier'
    assert result.viewpoint is None
    assert result.remaining_frontiers == 0


def test_line_of_sight_rejects_a_corner_squeeze_between_obstacles():
    grid = GridSnapshot(
        width=2,
        height=2,
        resolution=0.25,
        origin_x=0.0,
        origin_y=0.0,
        origin_yaw=0.0,
        cells=(0, 100, 100, 0),
    )

    assert not _line_is_clear(grid, (0, 0), (1, 1))


def test_return_path_requires_known_free_clearance_for_every_segment():
    grid = doorway_grid()
    known = [cell_center(grid, x, 3) for x in range(2, 5)]
    through_unknown = [cell_center(grid, 5, 3), cell_center(grid, 7, 3)]

    assert is_path_clear(grid, known, 0.1)
    assert not is_path_clear(grid, through_unknown, 0.1)
    assert not is_path_clear(grid, (), 0.1)
