"""Pure planar helpers for transforming ROS poses and laser points."""

from __future__ import annotations

import math
from numbers import Real

from .transforms import quaternion_to_yaw


def transform_point_2d(
    x: Real,
    y: Real,
    translation_x: Real,
    translation_y: Real,
    quaternion_x: Real,
    quaternion_y: Real,
    quaternion_z: Real,
    quaternion_w: Real,
) -> tuple[float, float]:
    """Apply a ROS TransformStamped-style planar transform to a point."""
    values = (x, y, translation_x, translation_y)
    if any(isinstance(value, bool) for value in values):
        raise TypeError('point and translation values must be numeric')
    converted = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in converted):
        raise ValueError('point and translation values must be finite')
    point_x, point_y, offset_x, offset_y = converted
    yaw = quaternion_to_yaw(
        quaternion_x,
        quaternion_y,
        quaternion_z,
        quaternion_w,
    )
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return (
        offset_x + cosine * point_x - sine * point_y,
        offset_y + sine * point_x + cosine * point_y,
    )


def transform_to_pose_2d(transform: object) -> dict[str, float]:
    """Extract a map-frame planar pose from a ROS TransformStamped."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    pose_x, pose_y = transform_point_2d(
        0.0,
        0.0,
        translation.x,
        translation.y,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
    )
    return {
        'x': pose_x,
        'y': pose_y,
        'yaw': quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        ),
    }


def apply_ros_transform_2d(
    points: tuple[tuple[float, float], ...],
    transform: object,
) -> list[dict[str, float]]:
    """Convert laser-frame points to map-frame JSON points."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    return [
        dict(
            zip(
                ('x', 'y'),
                transform_point_2d(
                    x,
                    y,
                    translation.x,
                    translation.y,
                    rotation.x,
                    rotation.y,
                    rotation.z,
                    rotation.w,
                ),
            )
        )
        for x, y in points
    ]


def occupancy_grid_payload(message: object) -> dict[str, object]:
    """Serialize map geometry and cells without dropping the origin yaw."""
    origin = message.info.origin
    width = int(message.info.width)
    height = int(message.info.height)
    resolution = float(message.info.resolution)
    cells = list(message.data)
    if width <= 0 or height <= 0 or width > 2048 or height > 2048:
        raise ValueError('map dimensions must be in [1, 2048]')
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError('map resolution must be finite and positive')
    if len(cells) != width * height:
        raise ValueError('map data length does not match its dimensions')
    if any(isinstance(cell, bool) or not isinstance(cell, int) for cell in cells):
        raise TypeError('map cells must be integers')
    if any(cell < -1 or cell > 100 for cell in cells):
        raise ValueError('map cells must be in [-1, 100]')
    return {
        'width': width,
        'height': height,
        'resolution': resolution,
        'origin': {
            'x': float(origin.position.x),
            'y': float(origin.position.y),
            'yaw': quaternion_to_yaw(
                origin.orientation.x,
                origin.orientation.y,
                origin.orientation.z,
                origin.orientation.w,
            ),
        },
        'data': cells,
    }
