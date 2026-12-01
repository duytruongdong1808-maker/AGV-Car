"""Dependency-free selection of safe, reachable viewpoints near map frontiers."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Sequence


MAX_OBSERVATION_DISTANCE_M = 1.2
ATTEMPT_EXCLUSION_RADIUS_M = 0.25
_CELL_HALF_DIAGONAL = math.sqrt(2.0) / 2.0


def _finite_number(value: object) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


@dataclass(frozen=True, slots=True)
class GridSnapshot:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    cells: tuple[int, ...]


@dataclass(frozen=True, slots=True)
class Viewpoint:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True, slots=True)
class Selection:
    viewpoint: Viewpoint | None
    outcome: str
    remaining_frontiers: int | None = None


def _valid_grid(grid: GridSnapshot) -> bool:
    if (
        isinstance(grid.width, bool)
        or not isinstance(grid.width, int)
        or grid.width <= 0
        or isinstance(grid.height, bool)
        or not isinstance(grid.height, int)
        or grid.height <= 0
        or isinstance(grid.resolution, bool)
        or not _finite_number(grid.resolution)
        or grid.resolution <= 0.0
        or not all(_finite_number(value) for value in (
            grid.origin_x, grid.origin_y, grid.origin_yaw,
        ))
        or not isinstance(grid.cells, tuple)
        or len(grid.cells) != grid.width * grid.height
    ):
        return False
    return all(isinstance(cell, int) and not isinstance(cell, bool) for cell in grid.cells)


def _world_to_cell(grid: GridSnapshot, x: float, y: float) -> tuple[int, int] | None:
    if not _finite_number(x) or not _finite_number(y):
        return None
    dx, dy = x - grid.origin_x, y - grid.origin_y
    cosine, sine = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    if not math.isfinite(local_x) or not math.isfinite(local_y):
        return None
    column = math.floor(local_x / grid.resolution)
    row = math.floor(local_y / grid.resolution)
    if column < 0 or row < 0 or column >= grid.width or row >= grid.height:
        return None
    return column, row


def _cell_center(grid: GridSnapshot, column: int, row: int) -> tuple[float, float]:
    local_x = (column + 0.5) * grid.resolution
    local_y = (row + 0.5) * grid.resolution
    cosine, sine = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    return (
        grid.origin_x + cosine * local_x - sine * local_y,
        grid.origin_y + sine * local_x + cosine * local_y,
    )


def _clearance_field(grid: GridSnapshot) -> list[int]:
    """Return conservative Chebyshev distance, in cells, from blocked cells.

    Eight-connected unit-cost propagation is linear and never overestimates
    Euclidean center distance. Subtracting a cell half-diagonal below converts
    it into a conservative lower bound on distance to an occupied cell area.
    """
    width, height = grid.width, grid.height
    distance = [-1] * (width * height)
    queue: deque[int] = deque()
    for index, value in enumerate(grid.cells):
        if value != 0:
            distance[index] = 0
            queue.append(index)
    if not queue:
        return [max(width, height) + 1] * (width * height)
    while queue:
        index = queue.popleft()
        row, column = divmod(index, width)
        next_distance = distance[index] + 1
        for dy in (-1, 0, 1):
            next_row = row + dy
            if next_row < 0 or next_row >= height:
                continue
            start = max(0, column - 1)
            end = min(width - 1, column + 1)
            for next_column in range(start, end + 1):
                if next_column == column and dy == 0:
                    continue
                next_index = next_row * width + next_column
                if distance[next_index] == -1:
                    distance[next_index] = next_distance
                    queue.append(next_index)
    return distance


def _safe_cell(
    grid: GridSnapshot,
    clearance: list[int],
    column: int,
    row: int,
    clearance_m: float,
) -> bool:
    if not (0 <= column < grid.width and 0 <= row < grid.height):
        return False
    index = row * grid.width + column
    if grid.cells[index] != 0:
        return False
    center_clearance = clearance[index] * grid.resolution
    conservative_surface_clearance = center_clearance - _CELL_HALF_DIAGONAL * grid.resolution
    if conservative_surface_clearance <= clearance_m:
        return False
    edge_distance = min(
        (column + 0.5) * grid.resolution,
        (grid.width - column - 0.5) * grid.resolution,
        (row + 0.5) * grid.resolution,
        (grid.height - row - 0.5) * grid.resolution,
    )
    return edge_distance > clearance_m


def _cell_center_inside_start_filter_box(
    grid: GridSnapshot,
    column: int,
    row: int,
    robot_xy: tuple[float, float],
    robot_yaw: float,
    half_length: float,
    half_width: float,
) -> bool:
    """Check whether a grid cell center lies in the active self-return mask."""
    robot_cosine, robot_sine = math.cos(robot_yaw), math.sin(robot_yaw)
    tolerance = grid.resolution * 1e-9
    world_x, world_y = _cell_center(grid, column, row)
    dx, dy = world_x - robot_xy[0], world_y - robot_xy[1]
    base_x = robot_cosine * dx + robot_sine * dy
    base_y = -robot_sine * dx + robot_cosine * dy
    return (
        abs(base_x) <= half_length + tolerance
        and abs(base_y) <= half_width + tolerance
    )


def _robot_footprint_seed_cells(
    grid: GridSnapshot,
    robot_xy: tuple[float, float],
    robot_yaw: float,
    half_length: float,
    half_width: float,
) -> set[int]:
    """Return free or unknown cell centers in the active self-return mask."""
    map_cosine, map_sine = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    robot_cosine, robot_sine = math.cos(robot_yaw), math.sin(robot_yaw)
    map_corners = []
    for base_x, base_y in (
        (-half_length, -half_width), (-half_length, half_width),
        (half_length, -half_width), (half_length, half_width),
    ):
        world_x = robot_xy[0] + robot_cosine * base_x - robot_sine * base_y
        world_y = robot_xy[1] + robot_sine * base_x + robot_cosine * base_y
        dx, dy = world_x - grid.origin_x, world_y - grid.origin_y
        map_corners.append((
            map_cosine * dx + map_sine * dy,
            -map_sine * dx + map_cosine * dy,
        ))
    if any(
        x < 0.0 or y < 0.0 or x > grid.width * grid.resolution
        or y > grid.height * grid.resolution
        for x, y in map_corners
    ):
        return set()
    column_start = max(
        0,
        math.floor(
            min(point[0] for point in map_corners) / grid.resolution
        ),
    )
    column_end = min(
        grid.width,
        math.ceil(
            max(point[0] for point in map_corners) / grid.resolution
        ),
    )
    row_start = max(
        0,
        math.floor(
            min(point[1] for point in map_corners) / grid.resolution
        ),
    )
    row_end = min(
        grid.height,
        math.ceil(
            max(point[1] for point in map_corners) / grid.resolution
        ),
    )
    result: set[int] = set()
    for row in range(row_start, row_end):
        for column in range(column_start, column_end):
            index = row * grid.width + column
            if (
                grid.cells[index] in {0, -1}
                and _cell_center_inside_start_filter_box(
                    grid, column, row, robot_xy, robot_yaw,
                    half_length, half_width,
                )
            ):
                result.add(index)
    return result


def _occupied_cell_near_robot_footprint(
    grid: GridSnapshot,
    robot_xy: tuple[float, float],
    half_length: float,
    half_width: float,
) -> bool:
    """Reject occupied cells that may overlap the robot's current footprint."""
    conservative_radius = (
        math.hypot(half_length, half_width)
        + _CELL_HALF_DIAGONAL * grid.resolution
    )
    for index, value in enumerate(grid.cells):
        if value in {0, -1}:
            continue
        center = _cell_center(grid, index % grid.width, index // grid.width)
        if math.dist(center, robot_xy) <= conservative_radius:
            return True
    return False


def _known_free_start_escape_cells(
    grid: GridSnapshot,
    robot_xy: tuple[float, float],
    radius_m: float,
    robot_radius_m: float,
) -> set[int]:
    """Return nearby known-free cells clear of occupied cells and map edges."""
    occupied_cells = tuple(
        0 if value == -1 else value for value in grid.cells
    )
    occupied_grid = GridSnapshot(
        grid.width, grid.height, grid.resolution,
        grid.origin_x, grid.origin_y, grid.origin_yaw, occupied_cells,
    )
    occupied_clearance = _clearance_field(occupied_grid)
    result: set[int] = set()
    for index, value in enumerate(grid.cells):
        if value != 0:
            continue
        column, row = index % grid.width, index // grid.width
        if math.dist(_cell_center(grid, column, row), robot_xy) > radius_m:
            continue
        if _safe_cell(
            occupied_grid, occupied_clearance, column, row, robot_radius_m,
        ):
            result.add(index)
    return result


def is_valid_viewpoint(
    grid: GridSnapshot,
    xy: tuple[float, float],
    clearance_m: float,
) -> bool:
    """Return whether a map-frame point is known free and footprint-clear."""
    if (
        not _valid_grid(grid)
        or not isinstance(xy, (tuple, list))
        or len(xy) != 2
        or not all(_finite_number(value) for value in xy)
        or not _finite_number(clearance_m)
        or clearance_m < 0.0
    ):
        return False
    cell = _world_to_cell(grid, xy[0], xy[1])
    if cell is None:
        return False
    field = _clearance_field(grid)
    return _safe_cell(grid, field, cell[0], cell[1], clearance_m)


def is_path_clear(
    grid: GridSnapshot,
    path_xy: Sequence[tuple[float, float]],
    clearance_m: float,
) -> bool:
    """Check that a path stays inside known free space with footprint clearance."""
    if (
        not _valid_grid(grid)
        or not isinstance(path_xy, (tuple, list))
        or not path_xy
        or not _finite_number(clearance_m)
        or clearance_m < 0.0
    ):
        return False
    points = tuple(
        (point[0], point[1])
        for point in path_xy
        if isinstance(point, (tuple, list))
        and len(point) == 2
        and all(_finite_number(value) for value in point)
    )
    if len(points) != len(path_xy):
        return False
    if any(_world_to_cell(grid, x, y) is None for x, y in points):
        return False

    clearance = _clearance_field(grid)
    segments = list(zip(points, points[1:])) or [(points[0], points[0])]
    sample_step = grid.resolution / 2.0
    for start, end in segments:
        distance = math.dist(start, end)
        samples = max(1, math.ceil(distance / sample_step))
        for sample in range(samples + 1):
            ratio = sample / samples
            x = start[0] + (end[0] - start[0]) * ratio
            y = start[1] + (end[1] - start[1]) * ratio
            cell = _world_to_cell(grid, x, y)
            if cell is None or not _safe_cell(
                grid, clearance, cell[0], cell[1], clearance_m,
            ):
                return False
    return True


def _line_is_clear(
    grid: GridSnapshot,
    start: tuple[int, int],
    end: tuple[int, int],
) -> bool:
    x, y = start
    target_x, target_y = end
    delta_x, delta_y = target_x - x, target_y - y
    count_x, count_y = abs(delta_x), abs(delta_y)
    step_x = 0 if delta_x == 0 else (1 if delta_x > 0 else -1)
    step_y = 0 if delta_y == 0 else (1 if delta_y > 0 else -1)
    moved_x = moved_y = 0

    def free(column: int, row: int) -> bool:
        return grid.cells[row * grid.width + column] == 0

    if not free(x, y):
        return False
    while moved_x < count_x or moved_y < count_y:
        cross_x = (1 + 2 * moved_x) * count_y
        cross_y = (1 + 2 * moved_y) * count_x
        if cross_x == cross_y:
            # At a grid corner, reject a ray that only squeezes between two
            # blocked cells touching at that corner.
            if not free(x + step_x, y) or not free(x, y + step_y):
                return False
            x += step_x
            y += step_y
            moved_x += 1
            moved_y += 1
        elif cross_x < cross_y:
            x += step_x
            moved_x += 1
        else:
            y += step_y
            moved_y += 1
        if not free(x, y):
            return False
    return True


def _frontiers(grid: GridSnapshot) -> list[tuple[int, int]]:
    result: list[tuple[int, int]] = []
    for row in range(grid.height):
        for column in range(grid.width):
            if grid.cells[row * grid.width + column] != 0:
                continue
            if any(
                0 <= neighbor_x < grid.width
                and 0 <= neighbor_y < grid.height
                and grid.cells[neighbor_y * grid.width + neighbor_x] == -1
                for neighbor_x, neighbor_y in (
                    (column - 1, row), (column + 1, row),
                    (column, row - 1), (column, row + 1),
                )
            ):
                result.append((column, row))
    return result


def _frontier_cluster_ids(frontiers: list[tuple[int, int]]) -> dict[tuple[int, int], int]:
    """Group touching frontier cells into eight-connected frontier regions."""
    remaining = set(frontiers)
    cluster_ids: dict[tuple[int, int], int] = {}
    cluster_id = 0
    while remaining:
        start = remaining.pop()
        cluster_ids[start] = cluster_id
        queue = deque([start])
        while queue:
            column, row = queue.popleft()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    neighbor = (column + dx, row + dy)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        cluster_ids[neighbor] = cluster_id
                        queue.append(neighbor)
        cluster_id += 1
    return cluster_ids


def _reachable_cells(
    grid: GridSnapshot,
    clearance: list[int],
    start: tuple[int, int],
    clearance_m: float,
    footprint_seed_cells: set[int] | None = None,
    known_free_escape_cells: set[int] | None = None,
) -> list[int]:
    distances = [-1] * (grid.width * grid.height)
    start_index = start[1] * grid.width + start[0]
    distances[start_index] = 0
    queue = deque([start_index])
    while queue:
        index = queue.popleft()
        row, column = divmod(index, grid.width)
        for next_column, next_row in (
            (column - 1, row), (column + 1, row),
            (column, row - 1), (column, row + 1),
        ):
            if not (
                0 <= next_column < grid.width
                and 0 <= next_row < grid.height
            ):
                continue
            next_index = next_row * grid.width + next_column
            if not (
                footprint_seed_cells is not None
                and next_index in footprint_seed_cells
            ) and not (
                known_free_escape_cells is not None
                and next_index in known_free_escape_cells
                and grid.cells[next_index] == 0
            ) and not _safe_cell(
                grid, clearance, next_column, next_row, clearance_m,
            ):
                continue
            if distances[next_index] != -1:
                continue
            distances[next_index] = distances[index] + 1
            queue.append(next_index)
    return distances


def select_viewpoint(
    grid: GridSnapshot,
    robot_xy: tuple[float, float],
    clearance_m: float,
    attempted_xy: Sequence[tuple[float, float]],
    *,
    robot_yaw: float | None = None,
    start_footprint: tuple[float, float] | None = None,
) -> Selection:
    """Choose the nearest reachable free viewpoint that can observe a frontier."""
    if (
        not _valid_grid(grid)
        or not isinstance(robot_xy, (tuple, list))
        or len(robot_xy) != 2
        or not all(_finite_number(value) for value in robot_xy)
        or not _finite_number(clearance_m)
        or clearance_m < 0.0
        or (
            start_footprint is not None
            and (
                not isinstance(start_footprint, (tuple, list))
                or len(start_footprint) != 2
                or not all(_finite_number(value) and value > 0.0
                           for value in start_footprint)
                or not _finite_number(robot_yaw)
            )
        )
    ):
        return Selection(None, 'invalid_map')
    start = _world_to_cell(grid, robot_xy[0], robot_xy[1])
    if start is None:
        return Selection(None, 'unsafe_start')

    clearance = _clearance_field(grid)
    footprint_seed_cells: set[int] | None = None
    known_free_escape_cells: set[int] | None = None
    reachability_grid = grid
    reachability_clearance = clearance
    start_index = start[1] * grid.width + start[0]
    if not _safe_cell(grid, clearance, start[0], start[1], clearance_m):
        if grid.cells[start_index] not in {0, -1} or start_footprint is None:
            return Selection(None, 'unsafe_start')
        assert robot_yaw is not None
        half_length, half_width = start_footprint
        footprint_seed_cells = _robot_footprint_seed_cells(
            grid, (robot_xy[0], robot_xy[1]), robot_yaw,
            half_length, half_width,
        )
        if start_index not in footprint_seed_cells:
            return Selection(None, 'unsafe_start')
        if _occupied_cell_near_robot_footprint(
            grid, (robot_xy[0], robot_xy[1]), half_length, half_width,
        ):
            return Selection(None, 'unsafe_start')
        cells = tuple(
            0 if index in footprint_seed_cells and value == -1 else value
            for index, value in enumerate(grid.cells)
        )
        reachability_grid = GridSnapshot(
            grid.width, grid.height, grid.resolution,
            grid.origin_x, grid.origin_y, grid.origin_yaw, cells,
        )
        reachability_clearance = _clearance_field(reachability_grid)
        robot_radius_m = math.hypot(half_length, half_width)
        escape_radius_m = (
            clearance_m + robot_radius_m
            + _CELL_HALF_DIAGONAL * grid.resolution
        )
        known_free_escape_cells = _known_free_start_escape_cells(
            grid, (robot_xy[0], robot_xy[1]), escape_radius_m,
            robot_radius_m,
        )
    frontiers = _frontiers(grid)
    if not frontiers:
        return Selection(None, 'no_frontier', 0)
    frontier_cluster_ids = _frontier_cluster_ids(frontiers)

    reachable = _reachable_cells(
        reachability_grid,
        reachability_clearance,
        start,
        clearance_m,
        footprint_seed_cells,
        known_free_escape_cells,
    )
    attempted = tuple(
        (float(point[0]), float(point[1]))
        for point in attempted_xy
        if isinstance(point, (tuple, list))
        and len(point) == 2
        and all(_finite_number(value) for value in point)
    )
    radius_cells = min(
        max(grid.width, grid.height),
        math.ceil(MAX_OBSERVATION_DISTANCE_M / grid.resolution),
    )
    candidates: list[tuple[int, int, int, Viewpoint]] = []
    eligible_clusters: set[int] = set()
    for frontier_x, frontier_y in frontiers:
        frontier_world = _cell_center(grid, frontier_x, frontier_y)
        row_start = max(0, frontier_y - radius_cells)
        row_end = min(grid.height - 1, frontier_y + radius_cells)
        column_start = max(0, frontier_x - radius_cells)
        column_end = min(grid.width - 1, frontier_x + radius_cells)
        for row in range(row_start, row_end + 1):
            for column in range(column_start, column_end + 1):
                index = row * grid.width + column
                if reachable[index] < 0 or not _safe_cell(
                    grid, clearance, column, row, clearance_m,
                ):
                    continue
                viewpoint_world = _cell_center(grid, column, row)
                if math.dist(viewpoint_world, robot_xy) <= ATTEMPT_EXCLUSION_RADIUS_M + 1e-9:
                    continue
                if math.dist(viewpoint_world, frontier_world) > MAX_OBSERVATION_DISTANCE_M:
                    continue
                if not _line_is_clear(grid, (column, row), (frontier_x, frontier_y)):
                    continue
                if any(
                    math.dist(viewpoint_world, prior) <= ATTEMPT_EXCLUSION_RADIUS_M + 1e-9
                    for prior in attempted
                ):
                    continue
                eligible_clusters.add(frontier_cluster_ids[(frontier_x, frontier_y)])
                yaw = math.atan2(
                    frontier_world[1] - viewpoint_world[1],
                    frontier_world[0] - viewpoint_world[0],
                )
                candidates.append((reachable[index], row, column,
                                   Viewpoint(viewpoint_world[0], viewpoint_world[1], yaw)))
    if not candidates:
        return Selection(None, 'blocked', 0)
    _, _, _, viewpoint = min(candidates, key=lambda item: (item[0], item[1], item[2]))
    return Selection(viewpoint, 'candidate', len(eligible_clusters))
