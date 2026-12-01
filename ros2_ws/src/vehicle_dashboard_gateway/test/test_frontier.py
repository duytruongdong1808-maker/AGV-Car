import math

import pytest

from vehicle_dashboard_gateway.frontier import GridSnapshot
from vehicle_dashboard_gateway.frontier import _line_is_clear
from vehicle_dashboard_gateway.frontier import _reachable_cells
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


def self_filtered_start_grid():
    """Build a known room with an unknown patch under the robot footprint."""
    width, height = 20, 12
    rows = [[0] * width for _ in range(height)]
    for column in range(width):
        rows[0][column] = -1
        rows[height - 1][column] = -1
    for row in range(height):
        rows[row][0] = -1
        rows[row][width - 1] = -1
    for row in range(3, 6):
        for column in range(3, 6):
            rows[row][column] = -1
    grid = GridSnapshot(
        width, height, 0.1, 0.0, 0.0, 0.0,
        tuple(cell for row in rows for cell in row),
    )
    return grid, cell_center(grid, 4, 4)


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


def test_unknown_cells_inside_current_footprint_can_seed_reachability():
    """Self-filtered unknown cells under the chassis may seed reachability."""
    grid, robot = self_filtered_start_grid()
    width = grid.width

    result = select_viewpoint(
        grid, robot, 0.1, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )

    assert grid.cells[4 * width + 4] == -1
    assert result.outcome == 'candidate'
    assert result.viewpoint is not None
    assert is_valid_viewpoint(
        grid, (result.viewpoint.x, result.viewpoint.y), 0.1,
    )
    assert math.dist((result.viewpoint.x, result.viewpoint.y), robot) > 0.25


def test_unknown_start_can_exit_local_clearance_annulus_on_known_free_cells():
    """Self-filtered starts can reach clear goals through known-free cells."""
    width, height, resolution = 80, 60, 0.1
    rows = [[0] * width for _ in range(height)]
    for column in range(width):
        rows[0][column] = rows[-1][column] = -1
    for row in range(height):
        rows[row][0] = rows[row][-1] = -1
    start_column, start_row = width // 2, height // 2
    for row in range(start_row - 2, start_row + 3):
        for column in range(start_column - 2, start_column + 3):
            rows[row][column] = -1
    grid = GridSnapshot(
        width, height, resolution, 0.0, 0.0, 0.0,
        tuple(cell for row in rows for cell in row),
    )
    robot = cell_center(grid, start_column, start_row)

    result = select_viewpoint(
        grid, robot, 0.5, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )

    assert result.outcome == 'candidate'
    assert result.viewpoint is not None
    assert is_valid_viewpoint(
        grid, (result.viewpoint.x, result.viewpoint.y), 0.5,
    )


def test_known_free_start_inside_self_filter_can_exit_unknown_clearance_annulus():
    """A free pose cell may still border self-filtered unknown footprint cells."""
    width, height, resolution = 80, 60, 0.1
    rows = [[0] * width for _ in range(height)]
    for column in range(width):
        rows[0][column] = rows[-1][column] = -1
    for row in range(height):
        rows[row][0] = rows[row][-1] = -1
    start_column, start_row = width // 2, height // 2
    for row in range(start_row - 2, start_row + 3):
        for column in range(start_column - 2, start_column + 3):
            rows[row][column] = -1
    rows[start_row][start_column] = 0
    grid = GridSnapshot(
        width, height, resolution, 0.0, 0.0, 0.0,
        tuple(cell for row in rows for cell in row),
    )
    robot = cell_center(grid, start_column, start_row)

    result = select_viewpoint(
        grid, robot, 0.5, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )

    assert result.outcome == 'candidate'
    assert result.viewpoint is not None
    assert is_valid_viewpoint(
        grid, (result.viewpoint.x, result.viewpoint.y), 0.5,
    )

    occupied_cells = list(grid.cells)
    occupied_cells[(start_row + 1) * width + start_column] = 100
    occupied_grid = GridSnapshot(
        width, height, resolution, 0.0, 0.0, 0.0, tuple(occupied_cells),
    )
    occupied_result = select_viewpoint(
        occupied_grid, robot, 0.5, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )
    assert occupied_result.outcome == 'unsafe_start'


def test_unknown_start_seed_respects_shifted_rotated_map_and_robot_pose():
    """The mask transforms cells through map and base yaw."""
    grid, _ = self_filtered_start_grid()
    origin_yaw = math.pi / 3.0
    shifted = GridSnapshot(
        grid.width, grid.height, grid.resolution, 2.0, -3.0, origin_yaw,
        grid.cells,
    )
    robot = cell_center(shifted, 4, 4)

    result = select_viewpoint(
        shifted, robot, 0.1, (), robot_yaw=origin_yaw,
        start_footprint=(0.2, 0.18),
    )

    assert result.outcome == 'candidate'


def test_start_footprint_seed_rejects_uncovered_unknown_or_occupied_cells():
    """Unknown cells outside the active filter mask still block the start."""
    grid, robot = self_filtered_start_grid()

    uncovered = select_viewpoint(
        grid, robot, 0.1, (), robot_yaw=0.0,
        start_footprint=(0.04, 0.04),
    )
    assert uncovered.outcome == 'blocked'

    occupied_cells = list(grid.cells)
    start_column = math.floor(robot[0] / grid.resolution)
    start_row = math.floor(robot[1] / grid.resolution)
    occupied_cells[(start_row + 1) * grid.width + start_column] = 100
    occupied = GridSnapshot(
        grid.width, grid.height, grid.resolution,
        grid.origin_x, grid.origin_y, grid.origin_yaw, tuple(occupied_cells),
    )
    result = select_viewpoint(
        occupied, robot, 0.1, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )
    assert result.outcome == 'unsafe_start'

    edge_cells = list(grid.cells)
    edge_cells[1 * grid.width + 1] = -1
    edge_grid = GridSnapshot(
        grid.width, grid.height, grid.resolution,
        grid.origin_x, grid.origin_y, grid.origin_yaw, tuple(edge_cells),
    )
    edge_robot = cell_center(edge_grid, 1, 1)
    edge_result = select_viewpoint(
        edge_grid, edge_robot, 0.1, (), robot_yaw=0.0,
        start_footprint=(0.2, 0.2),
    )
    assert edge_result.outcome == 'unsafe_start'


def test_footprint_seed_does_not_wrap_across_map_edges():
    """An out-of-bounds neighbor cannot alias a valid seed cell index."""
    grid = GridSnapshot(
        3, 2, 0.1, 0.0, 0.0, 0.0,
        (0, 100, -1, -1, 100, 100),
    )

    reachable = _reachable_cells(
        grid, [10] * len(grid.cells), (0, 1), 0.0, {2},
    )

    assert reachable[2] == -1


def test_unknown_cells_outside_footprint_seed_remain_blocked():
    """Reachability cannot cross an unknown cell beyond the current footprint."""
    grid = GridSnapshot(
        5, 1, 0.1, 0.0, 0.0, 0.0,
        (0, 0, -1, 0, 0),
    )

    reachable = _reachable_cells(
        grid, [10] * len(grid.cells), (0, 0), 0.0, {0}, {1, 3, 4},
    )

    assert reachable[1] >= 0
    assert reachable[2] == -1
    assert reachable[4] == -1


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
