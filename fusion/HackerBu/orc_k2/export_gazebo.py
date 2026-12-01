"""Export the ORC K2 assembly occurrences as world-frame binary STL meshes."""

import json
import math
import os
import struct

import adsk.fusion

DESIGN_NAME = "ORC_K2_Mecanum_AGV"
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONTRACT = {
    "chassis.stl": ("01_Chassis",),
    "motors.stl": ("02_Motor_Assemblies",),
    "electronics.stl": ("04_Electronics",),
    "lidar_box.stl": ("07_LiDAR_AsBuilt", "LiDAR_Box"),
    "lidar_rails.stl": ("07_LiDAR_AsBuilt", "LiDAR_Rails"),
    "lds02rr.stl": ("07_LiDAR_AsBuilt", "LDS02RR_LiDAR"),
    "conveyor_belt.stl": ("08_Conveyor", "Conveyor_Belt"),
    "conveyor_frame.stl": ("08_Conveyor", "Conveyor_Frame"),
    "conveyor_rollers.stl": ("08_Conveyor", "Conveyor_Rollers"),
    "conveyor_supports.stl": ("08_Conveyor", "Conveyor_Supports"),
    "conveyor_hardware.stl": ("08_Conveyor", "Conveyor_Hardware"),
    "wheel_fl.stl": ("03_Mecanum_Wheels", "Wheel_FL"),
    "wheel_fr.stl": ("03_Mecanum_Wheels", "Wheel_FR"),
    "wheel_rl.stl": ("03_Mecanum_Wheels", "Wheel_RL"),
    "wheel_rr.stl": ("03_Mecanum_Wheels", "Wheel_RR"),
}


def read_stl(path):
    """Read a binary STL and return its bytes, triangle count and vertex bounds."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 84:
        raise ValueError(f"Invalid binary STL: {path}")
    count = struct.unpack_from("<I", data, 80)[0]
    if not count or len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid binary STL triangle count: {path}")
    lo = [float("inf")] * 3
    hi = [float("-inf")] * 3
    for i in range(count):
        vertices = struct.unpack_from("<9f", data, 84 + 50 * i + 12)
        for j, value in enumerate(vertices):
            if not math.isfinite(value):
                raise ValueError(f"Non-finite vertex in {path}")
            axis = j % 3
            lo[axis] = min(lo[axis], value)
            hi[axis] = max(hi[axis], value)
    return data, count, [lo, hi]


def scale_stl(data, factor):
    """Scale only vertex coordinates, preserving the header, normals and attributes."""
    result = bytearray(data)
    count = struct.unpack_from("<I", result, 80)[0]
    if len(result) != 84 + 50 * count:
        raise ValueError("Invalid binary STL triangle count")
    for i in range(count):
        offset = 84 + 50 * i + 12
        vertices = struct.unpack_from("<9f", result, offset)
        struct.pack_into("<9f", result, offset, *(v * factor for v in vertices))
    return result


def bbox_matches(actual, expected, tolerance=0.5):
    return all(abs(actual[side][axis] - expected[side][axis]) <= tolerance
               for side in range(2) for axis in range(3))


def _occurrence(collection, name):
    matches = [collection.item(i) for i in range(collection.count)
               if collection.item(i).component.name == name]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one occurrence of {name}, found {len(matches)}")
    return matches[0]


def _check_visibility(occ, parent_visible=True):
    """Reject hidden bodies; an empty hidden import wrapper is harmless."""
    visible = parent_visible and occ.isLightBulbOn
    bodies = occ.bRepBodies
    for i in range(bodies.count):
        body = bodies.item(i)
        if not visible or not body.isLightBulbOn:
            raise RuntimeError(f"Hidden body in {occ.fullPathName}; cannot safely export occurrence")
    children = occ.childOccurrences
    for i in range(children.count):
        _check_visibility(children.item(i), visible)


def _bodies_bbox_mm(occ):
    """Union of body boxes (tight); occurrence.boundingBox can be loose on curved parts."""
    boxes = []
    stack = [occ]
    while stack:
        o = stack.pop()
        for i in range(o.bRepBodies.count):
            boxes.append(_bbox_mm(o.bRepBodies.item(i).boundingBox))
        stack.extend(o.childOccurrences.item(i) for i in range(o.childOccurrences.count))
    if not boxes:
        raise RuntimeError(f"No bodies to export in {occ.fullPathName}")
    return [[min(b[0][a] for b in boxes) for a in range(3)],
            [max(b[1][a] for b in boxes) for a in range(3)]]


def _bbox_mm(box):
    return [[getattr(point, axis) * 10.0 for axis in ("x", "y", "z")]
            for point in (box.minPoint, box.maxPoint)]


def run(out_dir):
    from . import util

    design = util.find_target_design(activate=True)
    if design is None:
        raise RuntimeError("ORC K2 design is not open")
    util.target_design()
    doc = util.app().activeDocument
    data_file = doc.dataFile
    if data_file is None or data_file.name != DESIGN_NAME:
        raise RuntimeError(f"Expected saved design {DESIGN_NAME}")
    os.makedirs(out_dir, exist_ok=True)
    results = {}
    for filename, names in CONTRACT.items():
        occ = _occurrence(design.rootComponent.occurrences, names[0])
        if not occ.isLightBulbOn:
            raise RuntimeError(f"Hidden occurrence: {names[0]}")
        for name in names[1:]:
            occ = _occurrence(occ.childOccurrences, name)
        _check_visibility(occ)
        expected = _bodies_bbox_mm(occ)
        path = os.path.join(out_dir, filename)
        options = design.exportManager.createSTLExportOptions(occ, path)
        options.isBinaryFormat = True
        refinement = adsk.fusion.MeshRefinementSettings
        options.meshRefinement = (refinement.MeshRefinementLow if filename.startswith("wheel_")
                                  else refinement.MeshRefinementMedium)
        if not design.exportManager.execute(options):
            raise RuntimeError(f"STL export failed: {filename}")
        data, _, bounds = read_stl(path)
        if not bbox_matches(bounds, expected):
            scaled_bounds = [[v * 10.0 for v in side] for side in bounds]
            if not bbox_matches(scaled_bounds, expected):
                raise RuntimeError(f"STL bounds do not match source in mm or cm: {filename}")
            with open(path, "wb") as f:
                f.write(scale_stl(data, 10.0))
        data, count, bounds = read_stl(path)
        if not bbox_matches(bounds, expected):
            raise RuntimeError(f"STL bounds differ from source by more than 0.5 mm: {filename}")
        if len(data) > 5_000_000:
            raise RuntimeError(f"STL exceeds 5 MB: {filename} ({len(data)} bytes)")
        results[filename] = {"triangles": count, "bytes": len(data), "bbox_mm": bounds}
        print(f"{filename}: {count} triangles, {len(data)} bytes")
    with open(os.path.join(HERE, "docs", "gazebo_meshes.json"), "w", encoding="utf-8") as f:
        json.dump({"design_name": data_file.name, "design_version": data_file.versionNumber,
                   "files": results}, f, indent=2)
    return results
