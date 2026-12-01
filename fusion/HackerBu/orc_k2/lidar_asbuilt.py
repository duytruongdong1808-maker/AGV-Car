"""Photo-derived front LiDAR envelope, not a manufacturing design.

All occurrences remain identity/world aligned. STEP solids carry the sensor
detail; conservative sensor-envelope pockets clear the blue box by 1.5 mm.
"""

import math
import os

import adsk.core
import adsk.fusion

from . import util


# Supplied STEP turret top relative to native Z=0 (base top); import checks 18..20 mm.
# Offline layout uses this nominal value; build uses the actual imported top.
NATIVE_TURRET_TOP_Z = 19.0


def _p(name, value, measure, unit="mm"):
    return ("UNVERIFIED_Lidar_AsBuilt_" + name, value, unit, "UNVERIFIED", measure)


PARAMS = [
    _p("Axis_X", 200, "Turret axis X ahead of wheelbase midpoint (user measurement 2026-11-19)"),
    _p("Axis_Y", 0, "Turret axis lateral offset from centreline (user measurement 2026-11-19)"),
    _p("Turret_Top_Z", 113, "Measure turret top height above ground"),
    _p("Scan_Plane_Above_Base", 6, "Optical scan height above STEP base top; measure"),
    _p("Yaw_Deg", 0, "Measure motor-can direction; 0 = motor can rearward (front photo shows an intact box face)", "deg"),
    _p("Box_X_Min", 125, "Measure rear face X of blue box; must enclose the rearward motor can"),
    _p("Box_X_Max", 260, "Measure front face X of blue box"),
    _p("Box_Width", 102, "Measure blue box outside width along Y"),
    _p("Box_Top_Z", 88, "Measure blue box lid height above ground"),
    _p("Box_Height", 38, "Measure blue box front-face height"),
    _p("Rail_Outer_Half_Width", 58, "Measure rail outer Y; front photo ~116 mm across both rails"),
    _p("Rail_Width", 7, "Measure each black rail width along Y; front photo ~7 mm beside the box"),
    _p("Rail_Z_Min", 47, "Measure underside height of black rails; default sits on Beam X top (47)"),
    _p("Rail_Z_Max", 68, "Measure top height of black rails"),
    _p("Rail_X_Start", 105, "Measure rail rear X at chassis overlap"),
    _p("Rail_X_End", 260, "Measure rail front X beside blue box"),
]


def _overlap(a, b):
    return all(min(a[1][i], b[1][i]) > max(a[0][i], b[0][i]) + 1e-6
               for i in range(3))


def layout(v):
    """Pure world-mm box/rail envelopes and target turret axis/top.

    Fusion reads angle parameters back in radians, as in lidar_mount.
    """
    p = lambda key: v["UNVERIFIED_Lidar_AsBuilt_" + key]
    if not all(math.isfinite(v[name]) for name, *_ in PARAMS):
        raise ValueError("lidar_asbuilt: parameters must be finite")
    half, outer, width = p("Box_Width") / 2, p("Rail_Outer_Half_Width"), p("Rail_Width")
    boxes = {
        "AsBuilt_Box": ((p("Box_X_Min"), -half, p("Box_Top_Z") - p("Box_Height")),
                        (p("Box_X_Max"), half, p("Box_Top_Z"))),
        "Rail_L": ((p("Rail_X_Start"), outer - width, p("Rail_Z_Min")),
                   (p("Rail_X_End"), outer, p("Rail_Z_Max"))),
        "Rail_R": ((p("Rail_X_Start"), -outer, p("Rail_Z_Min")),
                   (p("Rail_X_End"), -outer + width, p("Rail_Z_Max"))),
    }
    if any(not all(bb[1][i] > bb[0][i] for i in range(3)) for bb in boxes.values()):
        raise ValueError("lidar_asbuilt: box and rail dimensions must be positive")
    pairs = list(boxes.values())
    if any(_overlap(a, b) for i, a in enumerate(pairs) for b in pairs[i + 1:]):
        raise ValueError("lidar_asbuilt: box and rails must not overlap")
    return dict(boxes=boxes, turret_top=(p("Axis_X"), p("Axis_Y"), p("Turret_Top_Z")),
                scan_z=p("Turret_Top_Z") - NATIVE_TURRET_TOP_Z + p("Scan_Plane_Above_Base"),
                yaw=p("Yaw_Deg"))


def _bounds(body):
    bb = body.boundingBox
    return (tuple(getattr(bb.minPoint, k) * 10 for k in "xyz"),
            tuple(getattr(bb.maxPoint, k) * 10 for k in "xyz"))


def _import_sensor(occ):
    manager = util.app().importManager
    path = os.path.join(os.path.dirname(os.path.dirname(__file__)), "LDS02RR_LiDAR.step")
    options = manager.createSTEPImportOptions(path)
    options.isViewFit = False
    if not manager.importToTarget(options, occ.component):
        raise RuntimeError("lidar_asbuilt: STEP import failed: " + path)
    comp = occ.component
    for child in list(comp.allOccurrences):
        for body in list(child.bRepBodies):
            if body.moveToComponent(occ) is None:
                raise RuntimeError("lidar_asbuilt: could not flatten imported STEP body")
    # Keep the (now empty) import wrapper: deleting it orphans the CutPasteBodies
    # timeline features, which then fail on recompute.
    for i in range(comp.occurrences.count):
        comp.occurrences.item(i).isLightBulbOn = False
    bodies = list(comp.bRepBodies)
    if not bodies:
        raise RuntimeError("lidar_asbuilt: STEP imported no BRep bodies")
    turret = None
    for body in bodies:
        imported_name = body.name
        if imported_name.lower().replace(" ", "") == "body1":
            turret = body
        body.name = "LDS02RR_" + imported_name
        util.tag(body, "status", "PRELIMINARY")
        util.tag(body, "source", "Supplied LDS02RR_LiDAR.step; physical dimensions unverified")
    if turret is None:
        raise ValueError("lidar_asbuilt: expected STEP body1 rotating turret; inspect import")
    bb = _bounds(turret)
    if not (18 < bb[1][2] < 20 and 69 < bb[1][0] - bb[0][0] < 71):
        raise ValueError("lidar_asbuilt: unexpected STEP turret units/frame; inspect import")
    return bodies, turret


def _finish(body, name, rgb):
    body.name = name
    util.tag(body, "status", "PRELIMINARY")
    util.color(body, rgb, "LiDAR_AsBuilt_%d_%d_%d" % rgb)


def build(ctx):
    plan = layout(ctx.v)
    root = ctx.add(None, "07_LiDAR_AsBuilt")
    sensor = ctx.add(root, "LDS02RR_LiDAR")
    enclosure = ctx.add(root, "LiDAR_Box").component
    rails = ctx.add(root, "LiDAR_Rails").component
    bodies, turret = _import_sensor(sensor)
    native = _bounds(turret)
    radius = max(abs(native[j][i]) for j in (0, 1) for i in (0, 1))
    ax, ay, top = plan["turret_top"]
    moves = sensor.component.features.moveFeatures
    if abs(math.remainder(plan["yaw"], 2 * math.pi)) > 1e-9:  # Fusion rejects an identity Move
        rot = adsk.core.Matrix3D.create()
        rot.setToRotation(plan["yaw"], util.V3(0, 0, 1), util.P3(0, 0, 0))
        ri = moves.createInput2(util.collection(bodies))
        if not ri.defineAsFreeMove(rot):
            raise RuntimeError("lidar_asbuilt: yaw Move definition failed")
        moves.add(ri).name = "LDS02RR_AsBuilt_Yaw"
    # Z is based on the actual STEP turret top, not the old optical scan plane.
    mi = moves.createInput2(util.collection(list(sensor.component.bRepBodies)))
    if not mi.defineAsTranslateXYZ(util.vin(ax), util.vin(ay), util.vin(top - native[1][2]), True):
        raise RuntimeError("lidar_asbuilt: translation Move definition failed")
    moves.add(mi).name = "LDS02RR_AsBuilt_Placement"
    bodies = list(sensor.component.bRepBodies)
    turret_bb = _bounds(turret)
    box_bb = plan["boxes"]["AsBuilt_Box"]
    box = util.box(enclosure, *box_bb, name="AsBuilt_Box").bodies.item(0)
    # Conservative equivalent to sensor-tool cuts: expanded per-body AABBs.
    # Cut all tools together so an overlapping pocket never cuts only empty space.
    tools = []
    for body in bodies:
        bb = _bounds(body)
        pocket = (tuple(c - 1.5 for c in bb[0]), tuple(c + 1.5 for c in bb[1]))
        if _overlap(pocket, box_bb):
            tools.append(util.box(enclosure, *pocket, name="Sensor_Pocket_Tool").bodies.item(0))
        for name in ("Rail_L", "Rail_R"):
            if _overlap(bb, plan["boxes"][name]):
                raise ValueError("lidar_asbuilt: sensor envelope intersects " + name)
    if tools:
        combine = enclosure.features.combineFeatures
        inp = combine.createInput(box, util.collection(tools))
        inp.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
        inp.isKeepToolBodies = False  # Only envelope tools consumed; STEP bodies retained.
        combine.add(inp).name = "Sensor_Clearance_Pockets"
    if enclosure.bRepBodies.count != 1:
        raise ValueError("lidar_asbuilt: sensor pockets must leave one connected box")
    _finish(enclosure.bRepBodies.item(0), "AsBuilt_Box", (30, 105, 210))
    for name in ("Rail_L", "Rail_R"):
        _finish(util.box(rails, *plan["boxes"][name], name=name).bodies.item(0), name, (30, 30, 30))
    all_bounds = [_bounds(body) for comp in (sensor.component, enclosure, rails) for body in comp.bRepBodies]
    ctx.keepout("LIDAR_ASBUILT", tuple(min(bb[0][i] for bb in all_bounds) for i in range(3)),
                tuple(max(bb[1][i] for bb in all_bounds) for i in range(3)))
    ctx.keepout("LIDAR_SCAN_BAND", (ax - radius, ay - radius, turret_bb[0][2]),
                (ax + radius, ay + radius, turret_bb[1][2]))
    ctx.anchor("LIDAR_TURRET_TOP", (ax, ay, turret_bb[1][2]), (0, 0, 1),
               "Actual placed STEP turret top; photo-derived mounting is UNVERIFIED")
    scan_z = turret_bb[1][2] - native[1][2] + ctx.v["UNVERIFIED_Lidar_AsBuilt_Scan_Plane_Above_Base"]
    ctx.anchor("LIDAR_SCAN_PLANE", (ax, ay, scan_z), (0, 0, 1),
               "Optical scan height above actual placed STEP native base top; measure")
    ctx.note("LiDAR as-built: PRELIMINARY photo-derived box and solid-bar rails; "
             "1.5 mm expanded sensor-envelope pockets. Measure all mounting parameters before export.")
