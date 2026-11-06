"""World-aligned ROS frames and visible expansion reference planes; no solids."""

import json
import os

from . import params, util


PARAMS = [
    ("UNVERIFIED_Reference_Lidar_Rise", 40.0, "mm", "UNVERIFIED",
     "Reserved LDS02RR mount plane above hub top; measure future printed mount."),
    ("UNVERIFIED_Reference_Bumper_Gap", 5.0, "mm", "UNVERIFIED",
     "Reserved front expansion plane beyond catalogue chassis end; measure sensor mount."),
]


def _anchor(ctx, name):
    if name not in ctx.anchors:
        raise RuntimeError(f"reference: missing required anchor {name}")
    return ctx.anchors[name]


def _plane(comp, base, offset, name):
    inp = comp.constructionPlanes.createInput()
    if not inp.setByOffset(util.base_plane(comp, base), util.vin(offset)):
        raise RuntimeError(f"reference: cannot define {name}")
    plane = comp.constructionPlanes.add(inp)
    plane.name = name
    plane.isLightBulbOn = True
    return plane


def _position(p, status, source, **extra):
    return dict(mm=list(p), m=[x / 1000.0 for x in p],
                status=status, source=source, **extra)


def _scalar(mm, status, source):
    return dict(mm=mm, m=mm / 1000.0, status=status, source=source)


def build(ctx):
    v = ctx.v
    for name in ["IMU_CENTER", "HUB_CENTER_TOP", "PLATE_TOP_CENTER", "BATTERY_ZONE"]:
        _anchor(ctx, name)
    for corner in params.CORNERS:
        _anchor(ctx, f"WHEEL_CENTER_{corner}")
    rise = v["UNVERIFIED_Reference_Lidar_Rise"]
    if rise < 40.0:
        raise RuntimeError("reference: UNVERIFIED_Reference_Lidar_Rise must be >= 40 mm")
    if v["UNVERIFIED_Reference_Bumper_Gap"] < 5.0:
        raise RuntimeError("reference: reserved bumper gap must be >= 5 mm")

    top = ctx.add(None, "06_Reference_Geometry")
    frames = ctx.add(top, "Robot_Coordinate_Frame")
    axes = ctx.add(top, "Wheel_Axes")
    planes = ctx.add(top, "Mounting_Reference_Planes")
    util.joint_origin(frames, (0, 0, 0), "base_footprint")
    base = (0, 0, params.axle_z(v))
    util.joint_origin(frames, base, "base_link")
    ctx.note("base_link is at nominal wheel axle height by convention; base_footprint is ground origin.")
    triad = util.sketch(frames.component, name="base_link_XYZ_30mm")
    for label, delta in [("X_fwd", (30, 0, 0)), ("Y_left", (0, 30, 0)),
                         ("Z_up", (0, 0, 30))]:
        end = tuple(base[i] + delta[i] for i in range(3))
        line = triad.sketchCurves.sketchLines.addByTwoPoints(
            util.sk_pt(triad, *base, flat=False), util.sk_pt(triad, *end, flat=False))
        line.isConstruction = True
        # SketchLine has no Fusion name property: store its semantic name as metadata.
        util.tag(line, "name", label)
    triad.isLightBulbOn = True

    wheel_data = {}
    for corner, row in params.CORNERS.items():
        p = tuple(_anchor(ctx, f"WHEEL_CENTER_{corner}")["p"])
        expected = params.wheel_center(v, corner)
        if any(abs(p[i] - expected[i]) > 1e-5 for i in range(3)):
            raise RuntimeError(f"reference: WHEEL_CENTER_{corner} disagrees with shared wheel geometry")
        util.joint_origin(frames, p, row[4])
        half = v["UNVERIFIED_Wheel_Width"] / 2.0 + 10.0
        util.axis_line(axes.component, (p[0], p[1] - half, p[2]),
                       (p[0], p[1] + half, p[2]), name=f"axle_{corner}")
        wheel_data[corner] = _position(
            p, "REPO_PROFILE", "WHEEL_CENTER anchor; UNVERIFIED_Wheelbase/Track; Wheel_Diameter/2",
            frame=row[4], axis_status={"x": "REPO_PROFILE", "y": "REPO_PROFILE", "z": "VERIFIED"},
            note="Z uses nominal radius resting on ground; installed axle height is a convention.")

    imu = _anchor(ctx, "IMU_CENTER")
    # Research does not establish chip position; an unmarked note cannot verify it.
    imu_unverified = "UNVERIFIED" in imu["note"].upper() or "VERIFIED" not in imu["note"].upper()
    imu_name = "imu_link"
    imu_origin = util.joint_origin(frames, imu["p"], imu_name)
    util.tag(imu_origin, "status", "UNVERIFIED" if imu_unverified else "VERIFIED")
    util.tag(imu_origin, "source", imu["note"])
    # util.joint_origin's point sketch normally ends in _pt; give the requested exact sketch name.
    point_sketch = frames.component.sketches.item(frames.component.sketches.count - 1)
    point_sketch.name = "imu_link_UNVERIFIED" if imu_unverified else imu_name
    ctx.note(f"{imu_name}: {imu['note']}; axes world-aligned, physical IMU orientation unverified.")

    comp = planes.component
    plate_top = "UNVERIFIED_Plate_Bottom_Z + UNVERIFIED_Chassis_Thickness"
    hub_top = plate_top + " + UNVERIFIED_Hub_Standoff_Height + UNVERIFIED_Hub_Height"
    expected_top = params.hub_center(v)[2] + v["UNVERIFIED_Hub_Height"]
    if abs(_anchor(ctx, "HUB_CENTER_TOP")["p"][2] - expected_top) > 1e-5:
        raise RuntimeError("reference: HUB_CENTER_TOP disagrees with shared hub height expression")
    for name, base_plane, expr in [
        ("PLANE_ground", "XY", "0 mm"),
        ("PLANE_plate_top", "XY", plate_top),
        ("PLANE_plate_bottom", "XY", "UNVERIFIED_Plate_Bottom_Z"),
        ("PLANE_axle", "XY", "Wheel_Diameter / 2"),
        ("PLANE_hub_top", "XY", hub_top),
        ("PLANE_lidar_mount_reserved", "XY", hub_top + " + UNVERIFIED_Reference_Lidar_Rise"),
        ("PLANE_front_bumper_reserved", "YZ", "Chassis_Length / 2 + UNVERIFIED_Reference_Bumper_Gap"),
    ]:
        _plane(comp, base_plane, expr, name)
    ctx.note("LiDAR plane reserves space for future LDS02RR and printed mount; no LiDAR is modelled.")

    hub_under = params.hub_center(v)
    hub_center = (hub_under[0], hub_under[1], hub_under[2] + v["UNVERIFIED_Hub_Height"] / 2.0)
    data = {
        "schema_version": 1,
        "coordinate_convention": "+X forward, +Y left, +Z up; world-aligned axes; origin at ground centre",
        "wheel_radius": _scalar(params.wheel_radius(v), "VERIFIED", "OhStem nominal Wheel_Diameter / 2; not rolling calibration"),
        "wheelbase": _scalar(v["UNVERIFIED_Wheelbase"], "REPO_PROFILE", "config/robot/robot_params_real.yaml; not bench measured"),
        "wheel_track": _scalar(v["UNVERIFIED_Wheel_Track"], "REPO_PROFILE", "config/robot/robot_params_real.yaml; not bench measured"),
        "wheel_axle_centres": wheel_data,
        "hub_centre": _position(hub_center, "UNVERIFIED", "params.hub_center (underside) + half hub height; geometric case centre"),
        "battery_centre": _position(params.battery_center(v), "UNVERIFIED", "params.battery_center; placeholder envelope and mount selection"),
        "imu": _position(imu["p"], "UNVERIFIED" if imu_unverified else "VERIFIED",
                         "IMU_CENTER anchor: " + imu["note"], frame=imu_name,
                         orientation_status="UNVERIFIED"),
    }
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(here, "docs", "frames.json"), "w", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2)
        stream.write("\n")
