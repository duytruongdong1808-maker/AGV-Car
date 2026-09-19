# Copyright 2026 Truong Dong Duy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generate the committed P2 acceptance map from SDF collision geometry.

The default paths and map metadata intentionally match the checked-in demo
map.  Regeneration is explicit and reproducible through the command-line
options; no obstacle dimensions or poses are duplicated here.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

from sdf_geometry import BoxCollision, parse_world_geometry


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_WORLD = REPO_ROOT / "ros2_ws/src/vehicle_simulation/worlds/test_world.sdf"
DEFAULT_PGM = REPO_ROOT / "ros2_ws/src/vehicle_navigation/maps/demo_map.pgm"
DEFAULT_YAML = REPO_ROOT / "ros2_ws/src/vehicle_navigation/maps/demo_map.yaml"

DEFAULT_WIDTH = 320
DEFAULT_HEIGHT = 320
DEFAULT_RESOLUTION = 0.05
DEFAULT_ORIGIN_X = -8.0
DEFAULT_ORIGIN_Y = -8.0
MAX_VALUE = 255
OCCUPIED_VALUE = 0
FREE_VALUE = 254


def _validate_map_options(width: int, height: int, resolution: float) -> None:
    if width <= 0 or height <= 0:
        raise ValueError("width and height must be positive")
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError("resolution must be a finite positive number")


def _grid_span(
    lower: float,
    upper: float,
    resolution: float,
    cell_count: int,
) -> tuple[int, int]:
    """Convert one world interval to a clipped half-open cell span.

    Interior box boundaries use ``[floor(lower / r), floor(upper / r))``.
    This preserves the existing map's lower-inclusive/upper-exclusive pixel
    convention for boxes whose boundaries fall on or between cells.  A box
    crossing a finite map edge retains the partially covered edge cell; this
    is why the SDF walls centered on +/-8 m become the committed two-cell
    border instead of being rounded away at the map boundary.
    """

    if upper <= lower:
        return 0, 0
    lower_index = lower / resolution
    upper_index = upper / resolution
    start = _floor_grid_index(lower_index)
    stop = _floor_grid_index(upper_index)
    if lower_index <= 0.0:
        start = 0
        stop = _ceil_grid_index(upper_index)
    elif upper_index >= cell_count:
        stop = cell_count
        start = _floor_grid_index(lower_index)

    start = max(0, min(cell_count, start))
    stop = max(0, min(cell_count, stop))
    return start, max(start, stop)


def _floor_grid_index(value: float) -> int:
    """Floor a grid coordinate while neutralizing exact-boundary FP noise."""

    nearest = round(value)
    if math.isclose(value, nearest, rel_tol=0.0, abs_tol=1.0e-9):
        return nearest
    return math.floor(value)


def _ceil_grid_index(value: float) -> int:
    """Ceil a grid coordinate while neutralizing exact-boundary FP noise."""

    nearest = round(value)
    if math.isclose(value, nearest, rel_tol=0.0, abs_tol=1.0e-9):
        return nearest
    return math.ceil(value)


def _box_span(
    box: BoxCollision,
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
) -> tuple[int, int, int, int]:
    map_top_y = origin_y + height * resolution
    column_start, column_stop = _grid_span(
        box.min_x - origin_x,
        box.max_x - origin_x,
        resolution,
        width,
    )
    # PGM row zero is the map's +Y edge.  Convert the box's Y bounds into
    # that top-down index space before applying the same boundary rule.
    row_start, row_stop = _grid_span(
        map_top_y - box.max_y,
        map_top_y - box.min_y,
        resolution,
        height,
    )
    return row_start, row_stop, column_start, column_stop


def render_map(
    boxes: tuple[BoxCollision, ...],
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    resolution: float = DEFAULT_RESOLUTION,
    origin_x: float = DEFAULT_ORIGIN_X,
    origin_y: float = DEFAULT_ORIGIN_Y,
) -> list[list[int]]:
    """Render static box occupancy using the ROS PGM row orientation."""

    _validate_map_options(width, height, resolution)
    if not all(math.isfinite(value) for value in (origin_x, origin_y)):
        raise ValueError("map origin must contain finite values")
    grid = [[FREE_VALUE for _ in range(width)] for _ in range(height)]
    for box in boxes:
        row_start, row_stop, column_start, column_stop = _box_span(
            box, width, height, resolution, origin_x, origin_y
        )
        for row in range(row_start, row_stop):
            grid[row][column_start:column_stop] = [
                OCCUPIED_VALUE
            ] * (column_stop - column_start)
    return grid


def _format_extent(value: float) -> str:
    return format(value, ".15g")


def render_pgm(
    grid: list[list[int]],
    world_name: str,
    resolution: float,
) -> bytes:
    """Serialize the exact ASCII P2 representation used by demo_map.pgm."""

    height = len(grid)
    width = len(grid[0]) if height else 0
    extent_x = width * resolution
    extent_y = height * resolution
    lines = [
        "P2",
        (
            f"# {_format_extent(extent_x)} m x {_format_extent(extent_y)} m "
            f"demo map matching {world_name}; 0=occupied, 254=free"
        ),
        f"{width} {height}",
        str(MAX_VALUE),
    ]
    lines.extend(" ".join(str(value) for value in row) for row in grid)
    return ("\n".join(lines) + "\n").encode("ascii")


def render_yaml(pgm_path: Path, resolution: float, origin_x: float, origin_y: float) -> bytes:
    """Serialize the map metadata without requiring a YAML dependency."""

    text = (
        "# Copyright 2026 Truong Dong Duy\n"
        "#\n"
        "# Licensed under the Apache License, Version 2.0 (the \"License\");\n"
        "# you may not use this file except in compliance with the License.\n"
        "# You may obtain a copy of the License at\n"
        "#\n"
        "#     http://www.apache.org/licenses/LICENSE-2.0\n"
        "#\n"
        "# Unless required by applicable law or agreed to in writing, software\n"
        "# distributed under the License is distributed on an \"AS IS\" BASIS,\n"
        "# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.\n"
        "# See the License for the specific language governing permissions and\n"
        "# limitations under the License.\n"
        "\n"
        f"image: {pgm_path.name}\n"
        "mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{origin_x}, {origin_y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
    return text.encode("ascii")


def generate(
    world_path: Path,
    pgm_path: Path,
    yaml_path: Path,
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    resolution: float = DEFAULT_RESOLUTION,
    origin_x: float = DEFAULT_ORIGIN_X,
    origin_y: float = DEFAULT_ORIGIN_Y,
) -> None:
    """Parse one world and write its map and metadata outputs."""

    geometry = parse_world_geometry(world_path)
    if len(geometry.walls) != 4:
        raise ValueError(
            f"expected four room wall collision boxes in {world_path}, "
            f"found {len(geometry.walls)}"
        )
    grid = render_map(
        geometry.boxes,
        width=width,
        height=height,
        resolution=resolution,
        origin_x=origin_x,
        origin_y=origin_y,
    )
    pgm_path.parent.mkdir(parents=True, exist_ok=True)
    yaml_path.parent.mkdir(parents=True, exist_ok=True)
    pgm_path.write_bytes(
        render_pgm(grid, world_path.name, resolution)
    )
    yaml_path.write_bytes(render_yaml(pgm_path, resolution, origin_x, origin_y))


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate a deterministic P2 map from static SDF box collisions."
    )
    parser.add_argument("--world", type=Path, default=DEFAULT_WORLD)
    parser.add_argument("--pgm", type=Path, default=DEFAULT_PGM)
    parser.add_argument("--yaml", type=Path, default=DEFAULT_YAML)
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument("--origin-x", type=float, default=DEFAULT_ORIGIN_X)
    parser.add_argument("--origin-y", type=float, default=DEFAULT_ORIGIN_Y)
    return parser


def main(argv: list[str] | None = None) -> int:
    options = _build_parser().parse_args(argv)
    try:
        generate(
            options.world,
            options.pgm,
            options.yaml,
            width=options.width,
            height=options.height,
            resolution=options.resolution,
            origin_x=options.origin_x,
            origin_y=options.origin_y,
        )
    except (OSError, ValueError) as exc:
        print(f"map generation failed: {exc}", file=sys.stderr)
        return 1
    print(f"generated {options.pgm} and {options.yaml} from {options.world}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
