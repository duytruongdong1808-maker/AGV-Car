#!/usr/bin/env python3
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

"""Parse the axis-aligned static box geometry used by the simulation world.

This module intentionally depends only on the Python standard library.  The
map generator and the runtime navigation acceptance check share it so that a
world edit changes both the generated map and the ground-truth collision
envelope from the same SDF source.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET


_POSE_COMPONENTS = 6
_ZERO_TOLERANCE = 1.0e-12


@dataclass(frozen=True)
class _Pose:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass(frozen=True)
class BoxCollision:
    """A static SDF collision box expressed in world coordinates."""

    model_name: str
    collision_name: str
    x: float
    y: float
    z: float
    size_x: float
    size_y: float
    size_z: float

    @property
    def min_x(self) -> float:
        return self.x - self.size_x / 2.0

    @property
    def max_x(self) -> float:
        return self.x + self.size_x / 2.0

    @property
    def min_y(self) -> float:
        return self.y - self.size_y / 2.0

    @property
    def max_y(self) -> float:
        return self.y + self.size_y / 2.0

    @property
    def is_room_wall(self) -> bool:
        # The simulation world deliberately names its four room models
        # wall_*.  Use the model role rather than copying their dimensions.
        return self.model_name.casefold().startswith("wall")


@dataclass(frozen=True)
class RoomBounds:
    """The inner collision faces of the four room walls."""

    min_x: float
    max_x: float
    min_y: float
    max_y: float


@dataclass(frozen=True)
class WorldGeometry:
    """Static box collisions parsed from one SDF world."""

    boxes: tuple[BoxCollision, ...]

    @property
    def walls(self) -> tuple[BoxCollision, ...]:
        return tuple(box for box in self.boxes if box.is_room_wall)

    @property
    def obstacles(self) -> tuple[BoxCollision, ...]:
        return tuple(box for box in self.boxes if not box.is_room_wall)

    def room_bounds(self) -> RoomBounds:
        return derive_room_bounds(self.walls)


def _tag_name(element: ET.Element) -> str:
    """Return an XML tag without an optional namespace prefix."""

    return element.tag.rsplit("}", 1)[-1]


def _child(element: ET.Element, name: str) -> ET.Element | None:
    return next((item for item in element if _tag_name(item) == name), None)


def _children(element: ET.Element, name: str) -> list[ET.Element]:
    return [item for item in element if _tag_name(item) == name]


def _parse_numbers(text: str | None, expected: int, context: str) -> tuple[float, ...]:
    values = (text or "").split()
    if len(values) != expected:
        raise ValueError(
            f"{context} must contain {expected} numeric values, got {len(values)}"
        )
    try:
        parsed = tuple(float(value) for value in values)
    except ValueError as exc:
        raise ValueError(f"{context} contains a non-numeric value") from exc
    if not all(math.isfinite(value) for value in parsed):
        raise ValueError(f"{context} contains a non-finite value")
    return parsed


def _parse_pose(element: ET.Element, context: str) -> _Pose:
    pose = _child(element, "pose")
    if pose is None or not (pose.text or "").strip():
        return _Pose()
    if pose.get("relative_to"):
        raise ValueError(
            f"{context} uses pose relative_to={pose.get('relative_to')!r}; "
            "relative frame resolution is not supported"
        )
    values = _parse_numbers(pose.text, _POSE_COMPONENTS, f"{context} pose")
    return _Pose(*values)


def _compose(parent: _Pose, child: _Pose) -> _Pose:
    cos_yaw = math.cos(parent.yaw)
    sin_yaw = math.sin(parent.yaw)
    return _Pose(
        x=parent.x + cos_yaw * child.x - sin_yaw * child.y,
        y=parent.y + sin_yaw * child.x + cos_yaw * child.y,
        z=parent.z + child.z,
        roll=parent.roll + child.roll,
        pitch=parent.pitch + child.pitch,
        yaw=parent.yaw + child.yaw,
    )


def _require_axis_aligned(pose: _Pose, context: str) -> None:
    if any(
        abs(value) > _ZERO_TOLERANCE
        for value in (pose.roll, pose.pitch, pose.yaw)
    ):
        raise ValueError(
            f"{context} is rotated; only axis-aligned collision boxes are supported"
        )


def _parse_box(
    model: ET.Element,
    link: ET.Element,
    collision: ET.Element,
    model_pose: _Pose,
    link_pose: _Pose,
    collision_index: int,
    world_path: Path,
) -> BoxCollision | None:
    geometry = _child(collision, "geometry")
    if geometry is None:
        return None
    box = _child(geometry, "box")
    # Planes, meshes and other non-box geometry are intentionally ignored.
    # In particular, this excludes the floor plane from the occupancy map.
    if box is None:
        return None
    size = _child(box, "size")
    size_x, size_y, size_z = _parse_numbers(
        size.text if size is not None else None,
        3,
        f"{world_path}:{model.get('name', '<unnamed>')} collision size",
    )
    if size_x <= 0.0 or size_y <= 0.0 or size_z <= 0.0:
        raise ValueError(
            f"{world_path}:{model.get('name', '<unnamed>')} collision size "
            "must be positive"
        )

    model_name = model.get("name") or f"model_{collision_index}"
    collision_name = collision.get("name") or f"collision_{collision_index}"
    pose = _compose(_compose(model_pose, link_pose), _parse_pose(
        collision, f"{model_name}/{link.get('name', '<unnamed>')}/{collision_name}"
    ))
    _require_axis_aligned(pose, f"{model_name}/{collision_name}")
    return BoxCollision(
        model_name=model_name,
        collision_name=collision_name,
        x=pose.x,
        y=pose.y,
        z=pose.z,
        size_x=size_x,
        size_y=size_y,
        size_z=size_z,
    )


def parse_world_geometry(world_path: str | Path) -> WorldGeometry:
    """Parse static box collisions from an SDF world file.

    Model, link and collision translations are composed.  The current world
    is axis-aligned; a rotated box is rejected explicitly because silently
    replacing it with an axis-aligned approximation would change acceptance
    geometry without an intentional map update.
    """

    path = Path(world_path)
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise ValueError(f"unable to parse SDF {path}: {exc}") from exc

    worlds = [element for element in root.iter() if _tag_name(element) == "world"]
    if len(worlds) != 1:
        raise ValueError(f"{path} must contain exactly one world element")
    world = worlds[0]

    boxes: list[BoxCollision] = []
    collision_index = 0
    for model in _children(world, "model"):
        static_element = _child(model, "static")
        static = static_element.text if static_element is not None else None
        if (static or "").strip().casefold() != "true":
            continue
        model_pose = _parse_pose(model, f"{model.get('name', '<unnamed>')} model")
        for link in _children(model, "link"):
            link_pose = _parse_pose(
                link,
                f"{model.get('name', '<unnamed>')}/{link.get('name', '<unnamed>')} link",
            )
            for collision in _children(link, "collision"):
                parsed = _parse_box(
                    model,
                    link,
                    collision,
                    model_pose,
                    link_pose,
                    collision_index,
                    path,
                )
                collision_index += 1
                if parsed is not None:
                    boxes.append(parsed)
    return WorldGeometry(tuple(boxes))


def derive_room_bounds(walls: tuple[BoxCollision, ...] | list[BoxCollision]) -> RoomBounds:
    """Derive inner room limits from the four named wall collision boxes."""

    if len(walls) != 4:
        raise ValueError(f"expected four room wall boxes, found {len(walls)}")

    x_walls = [wall for wall in walls if wall.size_x < wall.size_y]
    y_walls = [wall for wall in walls if wall.size_y < wall.size_x]
    if len(x_walls) != 2 or len(y_walls) != 2:
        raise ValueError(
            "room walls must contain two boxes thin in X and two boxes thin in Y"
        )

    negative_x = min(x_walls, key=lambda wall: wall.x)
    positive_x = max(x_walls, key=lambda wall: wall.x)
    negative_y = min(y_walls, key=lambda wall: wall.y)
    positive_y = max(y_walls, key=lambda wall: wall.y)
    bounds = RoomBounds(
        min_x=negative_x.max_x,
        max_x=positive_x.min_x,
        min_y=negative_y.max_y,
        max_y=positive_y.min_y,
    )
    if bounds.min_x >= bounds.max_x or bounds.min_y >= bounds.max_y:
        raise ValueError(f"room wall collision faces do not enclose a room: {bounds}")
    return bounds


def parse_sdf_boxes(world_path: str | Path) -> tuple[BoxCollision, ...]:
    """Compatibility helper returning only the parsed static box tuple."""

    return parse_world_geometry(world_path).boxes
