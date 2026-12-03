"""Finite scan-observed coverage and conservative bootstrap selection."""
from dataclasses import dataclass
import math

from .frontier import (
    GridSnapshot, Selection, Viewpoint, ATTEMPT_EXCLUSION_RADIUS_M,
    MAX_OBSERVATION_DISTANCE_M, _cell_center, _clearance_field, _finite_number,
    _line_is_clear, _reachable_cells, _safe_cell, _valid_grid, _world_to_cell,
    is_path_clear,
)


@dataclass(frozen=True, slots=True)
class CoverageSelection:
    viewpoint: Viewpoint | None
    outcome: str
    remaining_cells: int | None = None


def _point(value):
    return (isinstance(value, (tuple, list)) and len(value) == 2
            and all(_finite_number(v) for v in value))


class MappingCoverage:
    def __init__(self, baseline: GridSnapshot):
        self.baseline = baseline
        self.remaining = ({i for i, value in enumerate(baseline.cells) if value == 0}
                          if _valid_grid(baseline) else set())

    def observe_scan(self, grid, sensor_xy, endpoints_xy):
        if not _valid_grid(self.baseline) or not _valid_grid(grid) or not _point(sensor_xy):
            return 0
        start = _world_to_cell(grid, *sensor_xy)
        if start is None or grid.cells[start[1] * grid.width + start[0]] != 0:
            return 0
        before = len(self.remaining)
        for end in endpoints_xy:
            if not _point(end):
                continue
            distance = math.dist(sensor_xy, end)
            # Reject out-of-map endpoints instead of extrapolating uncertain rays.
            if _world_to_cell(grid, *end) is None:
                continue
            steps = max(1, math.ceil(distance / (min(grid.resolution, self.baseline.resolution) / 4)))
            for step in range(steps + 1):
                ratio = step / steps
                point = (sensor_xy[0] + (end[0] - sensor_xy[0]) * ratio,
                         sensor_xy[1] + (end[1] - sensor_xy[1]) * ratio)
                cell = _world_to_cell(grid, *point)
                if cell is None or not _line_is_clear(grid, start, cell):
                    break
                baseline_cell = _world_to_cell(self.baseline, *point)
                if baseline_cell is not None:
                    self.remaining.discard(baseline_cell[1] * self.baseline.width + baseline_cell[0])
        return before - len(self.remaining)

    def select(self, grid, robot_xy, clearance_m, attempted_xy):
        if (not _valid_grid(self.baseline) or not _valid_grid(grid) or not _point(robot_xy)
                or not _finite_number(clearance_m) or clearance_m < 0):
            return CoverageSelection(None, 'invalid_map')
        start = _world_to_cell(grid, *robot_xy)
        field = _clearance_field(grid)
        if start is None or not _safe_cell(grid, field, *start, clearance_m):
            return CoverageSelection(None, 'unsafe_start', len(self.remaining))
        if not self.remaining:
            return CoverageSelection(None, 'complete', 0)
        reachable = _reachable_cells(grid, field, start, clearance_m)
        attempted = [p for p in attempted_xy if _point(p)]
        targets = []
        for index in sorted(self.remaining):
            point = _cell_center(self.baseline, index % self.baseline.width, index // self.baseline.width)
            cell = _world_to_cell(grid, *point)
            if cell is not None and grid.cells[cell[1] * grid.width + cell[0]] == 0:
                targets.append((point, cell))
        radius = MAX_OBSERVATION_DISTANCE_M
        candidates = sorted((dist, idx // grid.width, idx % grid.width)
                            for idx, dist in enumerate(reachable) if dist > 0)
        for dist, row, col in candidates:
            idx = row * grid.width + col
            col, row = idx % grid.width, idx // grid.width
            world = _cell_center(grid, col, row)
            if any(math.dist(world, p) <= ATTEMPT_EXCLUSION_RADIUS_M for p in attempted):
                continue
            for target, target_cell in targets:
                if math.dist(world, target) <= radius and _line_is_clear(grid, (col, row), target_cell):
                    x, y = world
                    return CoverageSelection(
                        Viewpoint(x, y, math.atan2(target[1] - y, target[0] - x)),
                        'candidate', len(self.remaining))
        return CoverageSelection(None, 'partial', len(self.remaining))


def select_bootstrap_viewpoint(grid, robot_xy, clearance_m, *, robot_yaw, start_footprint):
    if (not _valid_grid(grid) or not _point(robot_xy) or not _finite_number(robot_yaw)
            or not _point(start_footprint) or any(v <= 0 for v in start_footprint)
            or not _finite_number(clearance_m) or clearance_m < 0):
        return Selection(None, 'invalid_map')
    # A circle enclosing the footprint conservatively covers any heading.
    radius = max(clearance_m, math.hypot(*start_footprint))
    if not is_path_clear(grid, [robot_xy], radius):
        return Selection(None, 'unsafe_start')
    for distance in (0.5, 0.35, 0.2, grid.resolution):
        if distance > 0.5:
            continue
        for offset in (0., math.pi / 2, -math.pi / 2, math.pi):
            yaw = robot_yaw + offset
            target = (robot_xy[0] + distance * math.cos(yaw), robot_xy[1] + distance * math.sin(yaw))
            if is_path_clear(grid, [robot_xy, target], radius):
                return Selection(Viewpoint(*target, yaw), 'candidate')
    return Selection(None, 'blocked')
