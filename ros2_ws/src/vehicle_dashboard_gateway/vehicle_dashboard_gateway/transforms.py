"""Small, dependency-free conversions used by the dashboard gateway.

The gateway is a ROS node, but the data sent to the browser is deliberately
assembled through these pure helpers.  Keeping the geometry and command
limits independent of ``rclpy`` makes them usable in a unit-test-only build
and keeps safety-sensitive arithmetic easy to review.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
from typing import Iterable, Sequence


def _finite_float(value: Real, name: str) -> float:
    """Return *value* as a finite float or raise a useful validation error."""

    if isinstance(value, bool):
        raise TypeError(f"{name} must be numeric, not bool")
    try:
        converted = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise TypeError(f"{name} must be numeric") from exc
    if not math.isfinite(converted):
        raise ValueError(f"{name} must be finite")
    return converted


def clamp(value: Real, minimum: Real, maximum: Real) -> float:
    """Clamp a finite number to an inclusive finite interval.

    Rejecting non-finite inputs is intentional: a NaN or infinity must never
    reach a ROS velocity message or a browser map transform silently.
    """

    number = _finite_float(value, "value")
    lower = _finite_float(minimum, "minimum")
    upper = _finite_float(maximum, "maximum")
    if lower > upper:
        raise ValueError("minimum must not be greater than maximum")
    return min(max(number, lower), upper)


def quaternion_to_yaw(x: Real, y: Real, z: Real, w: Real) -> float:
    """Convert a quaternion to a normalized planar yaw in ``[-pi, pi]``.

    ROS normally supplies unit quaternions, but normalizing here also handles
    odometry/TF test fixtures and protects the conversion from scale drift.
    A zero-length or non-finite quaternion is invalid and raises an error.
    """

    components = tuple(
        _finite_float(component, name)
        for component, name in (
            (x, "x"),
            (y, "y"),
            (z, "z"),
            (w, "w"),
        )
    )
    norm = math.sqrt(sum(component * component for component in components))
    if norm == 0.0:
        raise ValueError("quaternion must have non-zero length")
    qx, qy, qz, qw = (component / norm for component in components)
    sin_y_cosp = 2.0 * (qw * qz + qx * qy)
    cos_y_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(sin_y_cosp, cos_y_cosp)


@dataclass(frozen=True, slots=True)
class MapGeometry:
    """The geometric fields needed to project an OccupancyGrid.

    ``origin_x``/``origin_y`` and ``origin_yaw`` describe the pose of the
    grid's cell ``(0, 0)`` in the world.  Grid coordinates use the ROS
    convention (x right, y up from the origin); browser pixels use a top-left
    origin, so :func:`world_to_pixel` flips the row index vertically.
    """

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0

    def __post_init__(self) -> None:
        if isinstance(self.width, bool) or not isinstance(self.width, int):
            raise TypeError("width must be an integer")
        if isinstance(self.height, bool) or not isinstance(self.height, int):
            raise TypeError("height must be an integer")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("width and height must be positive")
        object.__setattr__(
            self, "resolution", _finite_float(self.resolution, "resolution")
        )
        if self.resolution <= 0.0:
            raise ValueError("resolution must be greater than zero")
        object.__setattr__(self, "origin_x", _finite_float(self.origin_x, "origin_x"))
        object.__setattr__(self, "origin_y", _finite_float(self.origin_y, "origin_y"))
        object.__setattr__(
            self, "origin_yaw", _finite_float(self.origin_yaw, "origin_yaw")
        )


def _rotate(x: float, y: float, angle: float) -> tuple[float, float]:
    cosine = math.cos(angle)
    sine = math.sin(angle)
    return cosine * x - sine * y, sine * x + cosine * y


def world_to_grid_cell(
    world_x: Real,
    world_y: Real,
    geometry: MapGeometry,
    *,
    clamp_to_bounds: bool = False,
) -> tuple[int, int]:
    """Project a world point into an OccupancyGrid cell coordinate.

    The returned coordinate can be outside the map unless
    ``clamp_to_bounds`` is true.  This default is useful for callers that need
    to distinguish an off-map point from a point on the map edge.
    """

    x = _finite_float(world_x, "world_x") - geometry.origin_x
    y = _finite_float(world_y, "world_y") - geometry.origin_y
    local_x, local_y = _rotate(x, y, -geometry.origin_yaw)
    cell_x = math.floor(local_x / geometry.resolution)
    cell_y = math.floor(local_y / geometry.resolution)
    if clamp_to_bounds:
        cell_x = min(max(cell_x, 0), geometry.width - 1)
        cell_y = min(max(cell_y, 0), geometry.height - 1)
    return cell_x, cell_y


def grid_cell_to_world(
    cell_x: int,
    cell_y: int,
    geometry: MapGeometry,
    *,
    center: bool = True,
) -> tuple[float, float]:
    """Project an OccupancyGrid cell back to world coordinates.

    By default the cell center is returned.  Pass ``center=False`` to get the
    lower-left corner of the cell.  Coordinates are allowed outside the map so
    this function remains the inverse of the unbounded grid conversion.
    """

    if isinstance(cell_x, bool) or not isinstance(cell_x, int):
        raise TypeError("cell_x must be an integer")
    if isinstance(cell_y, bool) or not isinstance(cell_y, int):
        raise TypeError("cell_y must be an integer")
    offset = 0.5 if center else 0.0
    local_x = (cell_x + offset) * geometry.resolution
    local_y = (cell_y + offset) * geometry.resolution
    world_offset_x, world_offset_y = _rotate(local_x, local_y, geometry.origin_yaw)
    return (
        geometry.origin_x + world_offset_x,
        geometry.origin_y + world_offset_y,
    )


def world_to_pixel(
    world_x: Real,
    world_y: Real,
    geometry: MapGeometry,
    *,
    clip_to_bounds: bool = False,
) -> tuple[int, int] | None:
    """Project a world point to a top-left-origin map pixel.

    A pixel is represented by its containing grid cell.  With the default
    ``clip_to_bounds=False``, off-map points return ``None``; enabling clipping
    clamps them to the nearest edge pixel.
    """

    cell_x, cell_y = world_to_grid_cell(world_x, world_y, geometry)
    if clip_to_bounds:
        cell_x = min(max(cell_x, 0), geometry.width - 1)
        cell_y = min(max(cell_y, 0), geometry.height - 1)
    elif not (0 <= cell_x < geometry.width and 0 <= cell_y < geometry.height):
        return None
    return cell_x, geometry.height - 1 - cell_y


def pixel_to_world(
    pixel_x: int,
    pixel_y: int,
    geometry: MapGeometry,
    *,
    center: bool = True,
    clip_to_bounds: bool = False,
) -> tuple[float, float] | None:
    """Project a top-left-origin map pixel to world coordinates."""

    if isinstance(pixel_x, bool) or not isinstance(pixel_x, int):
        raise TypeError("pixel_x must be an integer")
    if isinstance(pixel_y, bool) or not isinstance(pixel_y, int):
        raise TypeError("pixel_y must be an integer")
    if clip_to_bounds:
        pixel_x = min(max(pixel_x, 0), geometry.width - 1)
        pixel_y = min(max(pixel_y, 0), geometry.height - 1)
    elif not (0 <= pixel_x < geometry.width and 0 <= pixel_y < geometry.height):
        return None
    return grid_cell_to_world(
        pixel_x,
        geometry.height - 1 - pixel_y,
        geometry,
        center=center,
    )


def _validate_max_points(max_points: int | None) -> int | None:
    if max_points is None:
        return None
    if isinstance(max_points, bool) or not isinstance(max_points, int):
        raise TypeError("max_points must be an integer or None")
    if max_points <= 0:
        raise ValueError("max_points must be greater than zero")
    return max_points


def downsample_points(
    points: Iterable[Sequence[Real]],
    max_points: int | None,
) -> tuple[tuple[float, float], ...]:
    """Evenly downsample finite 2-D points while preserving their order."""

    limit = _validate_max_points(max_points)
    converted: list[tuple[float, float]] = []
    for index, point in enumerate(points):
        try:
            point_x, point_y = point
        except (TypeError, ValueError) as exc:
            raise ValueError(f"point {index} must contain exactly two values") from exc
        converted.append(
            (
                _finite_float(point_x, f"point {index} x"),
                _finite_float(point_y, f"point {index} y"),
            )
        )
    if limit is None or len(converted) <= limit:
        return tuple(converted)
    count = len(converted)
    return tuple(converted[(index * count) // limit] for index in range(limit))


def laser_scan_to_points(
    ranges: Iterable[Real],
    angle_min: Real,
    angle_increment: Real,
    range_min: Real = 0.0,
    range_max: Real = math.inf,
    *,
    max_points: int | None = None,
) -> tuple[tuple[float, float], ...]:
    """Convert finite, in-range LaserScan samples to ``(x, y)`` points.

    Invalid samples are skipped rather than clamped: a missing return should
    not become a false obstacle.  Downsampling occurs after filtering so the
    requested point budget describes the data sent to the browser.
    """

    angle = _finite_float(angle_min, "angle_min")
    increment = _finite_float(angle_increment, "angle_increment")
    minimum = _finite_float(range_min, "range_min")
    if minimum < 0.0:
        raise ValueError("range_min must not be negative")
    if isinstance(range_max, bool):
        raise TypeError("range_max must be numeric, not bool")
    try:
        maximum = float(range_max)
    except (TypeError, ValueError, OverflowError) as exc:
        raise TypeError("range_max must be numeric") from exc
    if math.isnan(maximum) or maximum <= 0.0:
        raise ValueError("range_max must be positive")
    if minimum > maximum:
        raise ValueError("range_min must not be greater than range_max")

    _validate_max_points(max_points)
    points: list[tuple[float, float]] = []
    for sample in ranges:
        try:
            distance = float(sample)
        except (TypeError, ValueError, OverflowError):
            distance = math.nan
        if math.isfinite(distance) and minimum <= distance <= maximum:
            points.append(
                (
                    distance * math.cos(angle),
                    distance * math.sin(angle),
                )
            )
        angle += increment
    return downsample_points(points, max_points)


def try_laser_scan_to_points(
    ranges: Iterable[Real],
    angle_min: Real,
    angle_increment: Real,
    range_min: Real = 0.0,
    range_max: Real = math.inf,
    *,
    max_points: int | None = None,
) -> tuple[tuple[float, float], ...] | None:
    """Convert a scan from a callback without propagating malformed metadata."""
    try:
        return laser_scan_to_points(
            ranges,
            angle_min,
            angle_increment,
            range_min,
            range_max,
            max_points=max_points,
        )
    except (TypeError, ValueError, OverflowError):
        return None


@dataclass(frozen=True, slots=True)
class TeleopLimits:
    """Inclusive mecanum teleoperation velocity limits in SI units."""

    vx_min: float = -0.35
    vx_max: float = 0.50
    vy_min: float = -0.40
    vy_max: float = 0.40
    wz_min: float = -1.20
    wz_max: float = 1.20

    def __post_init__(self) -> None:
        values = (
            ("vx_min", self.vx_min),
            ("vx_max", self.vx_max),
            ("vy_min", self.vy_min),
            ("vy_max", self.vy_max),
            ("wz_min", self.wz_min),
            ("wz_max", self.wz_max),
        )
        for name, value in values:
            object.__setattr__(self, name, _finite_float(value, name))
        if self.vx_min > self.vx_max:
            raise ValueError("vx_min must not be greater than vx_max")
        if self.vy_min > self.vy_max:
            raise ValueError("vy_min must not be greater than vy_max")
        if self.wz_min > self.wz_max:
            raise ValueError("wz_min must not be greater than wz_max")

    def apply(self, vx: Real, vy: Real, wz: Real) -> tuple[float, float, float]:
        """Clamp a dashboard command to all three configured axes."""

        return (
            clamp(vx, self.vx_min, self.vx_max),
            clamp(vy, self.vy_min, self.vy_max),
            clamp(wz, self.wz_min, self.wz_max),
        )


DEFAULT_TELEOP_LIMITS = TeleopLimits()


def clamp_teleop(
    vx: Real,
    vy: Real,
    wz: Real,
    limits: TeleopLimits = DEFAULT_TELEOP_LIMITS,
) -> tuple[float, float, float]:
    """Clamp ``(vx, vy, wz)`` to the dashboard's safety limits."""

    if not isinstance(limits, TeleopLimits):
        raise TypeError("limits must be a TeleopLimits instance")
    return limits.apply(vx, vy, wz)
