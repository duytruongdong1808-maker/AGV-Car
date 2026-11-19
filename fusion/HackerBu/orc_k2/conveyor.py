"""Static photo-derived conveyor envelope; all dimensions require measurement.

REP-103 world millimetres, identity occurrences, no moving parts or joints.
The belt is a smooth stadium shell with a flat return. Supports have outboard
upper uprights and inward-leaning lower plates, below the belt return. Rebuild
after parameter edits; this is an export envelope, not a manufacturing model.
"""

import math

from . import params, util


def _p(name, value, measure):
    return ("UNVERIFIED_Conveyor_" + name, value, "mm", "UNVERIFIED", measure)


PARAMS = [
    _p("Belt_Length", 500, "Measure overall belt length including both rounded ends"),
    _p("Belt_Width", 245, "Measure belt outer width along Y"),
    _p("Belt_Thickness", 8, "Measure modular link radial thickness"),
    _p("Top_Z", 231, "Belt top from a 47 mm scan-to-underside gap (user measurement 2026-11-19)"),
    _p("Plate_Height", 68, "Measure side plate height and semicircular end diameter"),
    _p("Lidar_Clearance", 10, "Minimum gap turret top -> belt underside; measure installed gap"),
    _p("Plate_Thickness", 6, "Measure each white side plate thickness along Y"),
    _p("Center_X", 23, "Measure conveyor centre forward of wheelbase midpoint"),
    _p("Support_Center_X", 0, "Centre of the support walls along X (user measurement 2026-11-19)"),
    _p("Support_Span", 225, "Length of the support walls along X (user measurement 2026-11-19)"),
    _p("Support_Upright_Width", 25, "Measure each U upright width along X"),
    _p("Support_Bar_Height", 20, "Measure U bottom bar vertical height"),
    _p("Support_Scan_Bar_Height", 30, "Measure horizontal scan-bar vertical height"),
    _p("Support_Scan_Bar_Offset", 0, "Measure scan-bar centre Z minus optical scan Z"),
    _p("Support_Scan_Bar_Margin", 5, "Measure minimum scan-plane distance to scan-bar top/bottom edges"),
    _p("Support_Scan_Bar_Half_Width", 85, "Absolute Y of the inner scan face (user measurement 2026-11-19)"),
    _p("Support_Thickness", 6, "Measure support lateral thickness along Y, not normal to slope"),
    _p("Support_Base_Half_Width", 70, "Measure absolute Y of support inboard face at chassis top"),
    _p("Support_Belt_Clearance", 2, "Measure vertical gap from belt return underside to support slope knee"),
    _p("Bearing_Length", 24, "Measure rear bearing block envelope along X"),
    _p("Bearing_Height", 44, "Measure rear pillow-block envelope along Z"),
    _p("Bearing_Depth", 12, "Measure rear bearing block projection outside right plate"),
    _p("Tensioner_Length", 16, "Measure front screw tensioner block envelope along X"),
    _p("Tensioner_Height", 24, "Measure front tensioner block envelope along Z"),
    _p("Tensioner_Depth", 12, "Measure tensioner projection outside right plate"),
    _p("Tensioner_Offset_X", 35, "Measure tensioner centre distance rearward of drive roller axis"),
    _p("Motor_Radius", 22, "Measure orange belt motor housing radius"),
    _p("Motor_Length", 38, "Measure belt motor projection outside right plate along Y"),
]


def _envelope(boxes):
    return (tuple(min(bb[0][i] for bb in boxes) for i in range(3)),
            tuple(max(bb[1][i] for bb in boxes) for i in range(3)))


def _support_hits(piece, box):
    """Exact prism/AABB overlap: clip Z, then evaluate the linear Y faces."""
    x0, x1 = piece["x"]
    a, b, c, d = piece["section"]  # bottom in/out, top out/in
    za, zb = max(a[1], box[0][2]), min(c[1], box[1][2])
    if min(x1, box[1][0]) <= max(x0, box[0][0]) or za >= zb:
        return False
    ys = [p[0] + (q[0] - p[0]) * (z - p[1]) / (q[1] - p[1])
          for p, q in ((a, d), (b, c)) for z in (za, zb)]
    return min(max(ys), box[1][1]) > max(min(ys), box[0][1]) + 1e-6


def _ray_hits(origin, direction, rectangle):
    """Closed XY rectangle/ray intersection, including surfaces, within 2 m."""
    enter, leave = 0.0, 2000.0
    for i in (0, 1):
        if abs(direction[i]) < 1e-12:
            if not rectangle[0][i] <= origin[i] <= rectangle[1][i]:
                return False
        else:
            a, b = sorted((corner[i] - origin[i]) / direction[i] for corner in rectangle)
            enter, leave = max(enter, a), min(leave, b)
    return enter <= leave


def _scan_blocked(plan, scan):
    """360 integer-degree rays against exact horizontal sections of built solids."""
    z = scan[2]
    sections = []
    for pieces in plan["supports"].values():
        for piece in pieces:
            a, b, c, d = piece["section"]
            if a[1] <= z <= c[1]:
                ys = [p[0] + (q[0] - p[0]) * (z - p[1]) / (q[1] - p[1])
                      for p, q in ((a, d), (b, c))]
                sections.append(((piece["x"][0], min(ys)), (piece["x"][1], max(ys))))
    for name, bb in plan["boxes"].items():
        if name in plan["supports"] or not bb[0][2] <= z <= bb[1][2]:
            continue
        if name == "Belt_Envelope" or name in plan["plates"]:
            radius = plan["outer_radius"] if name == "Belt_Envelope" else plan["plate_radius"]
            dz = z - plan["axis_z"]
            dx = math.sqrt(max(0, radius * radius - dz * dz))
            rear, front = plan["end_x"]
            intervals = [(rear - dx, front + dx)]
            if name == "Belt_Envelope" and abs(dz) < plan["plate_radius"]:
                inner = math.sqrt(plan["plate_radius"] ** 2 - dz * dz)
                intervals = [(rear - dx, rear - inner), (front + inner, front + dx)]
            sections.extend(((xa, bb[0][1]), (xb, bb[1][1])) for xa, xb in intervals)
        elif name in plan["rollers"] or name == "Belt_Motor":
            p0, p1, radius = plan["motor"] if name == "Belt_Motor" else plan["rollers"][name]
            dx = math.sqrt(max(0, radius * radius - (z - p0[2]) ** 2))
            sections.append(((p0[0] - dx, p0[1]), (p0[0] + dx, p1[1])))
        else:  # Box-shaped hardware.
            sections.append((bb[0][:2], bb[1][:2]))
    blocked = [degree for degree in range(-180, 180)
               if any(_ray_hits(scan, (math.cos(math.radians(degree)), math.sin(math.radians(degree))),
                                section) for section in sections)]
    front = [degree for degree in blocked if -90 <= degree <= 90]
    if front:
        raise ValueError("conveyor: front LiDAR rays blocked at scan %s within 2000 mm: %s deg" %
                         (repr(scan), repr(front)))
    return blocked


def _scan_sectors(blocked):
    sectors = []
    for degree in blocked:
        if sectors and degree == sectors[-1][1] + 1:
            sectors[-1][1] = degree
        else:
            sectors.append([degree, degree])
    return ", ".join(str(a) if a == b else "%d..%d" % (a, b) for a, b in sectors) or "none"


def layout(v, keepouts=None, lidar_top=None, scan=None):
    """Pure geometry in mm; optionally reject support/drivetrain intersections.

    keepouts uses Ctx's name -> (min_corner, max_corner) format. Each support
    piece is a convex YZ section extruded over its X interval; its large overall
    bbox is not treated as solid across either the U opening or the slope.
    lidar_top raises the module for turret clearance; chassis-seated feet stay
    fixed and supports grow taller. Measured parameters are never changed.
    scan places each cross-bar's inner face at the measured Y and certifies the front 180 degrees.
    """
    p = lambda key: v["UNVERIFIED_Conveyor_" + key]
    dimensions = {name.removeprefix("UNVERIFIED_Conveyor_"): v[name]
                  for name, *_ in PARAMS if not name.endswith(("_Center_X", "_Scan_Bar_Offset"))}
    for name, value in dimensions.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError("conveyor: positive finite dimension required: " + name)
    for name in ("Center_X", "Support_Center_X", "Support_Scan_Bar_Offset"):
        if not math.isfinite(p(name)):
            raise ValueError("conveyor: " + name + " must be finite")
    r, t = p("Plate_Height") / 2, p("Belt_Thickness")
    outer_r = r + t
    distance = p("Belt_Length") - 2 * outer_r
    if distance <= 0:
        raise ValueError("conveyor: stadium needs positive distance between end centres")
    cx, half = p("Center_X"), p("Belt_Width") / 2
    rear, front = cx - distance / 2, cx + distance / 2
    if lidar_top is not None and not math.isfinite(lidar_top):
        raise ValueError("conveyor: lidar_top must be finite")
    raise_mm = (max(0, lidar_top + p("Lidar_Clearance") - (p("Top_Z") - 2 * outer_r))
                if lidar_top is not None else 0)
    top_z = p("Top_Z") + raise_mm
    z = top_z - outer_r
    plate_t = p("Plate_Thickness")
    if 2 * plate_t >= p("Belt_Width"):
        raise ValueError("conveyor: side plates leave no roller width")
    belt = ((rear - outer_r, -half, z - outer_r),
            (front + outer_r, half, z + outer_r))
    if lidar_top is not None:
        assert belt[0][2] + 1e-9 >= lidar_top + p("Lidar_Clearance")
    boxes = {"Belt_Envelope": belt}
    plates = {}
    for side, y0, y1 in (("L", half - plate_t, half), ("R", -half, -half + plate_t)):
        name = "Side_Plate_" + side
        plates[name] = (y0, y1)
        boxes[name] = ((rear - r, y0, z - r), (front + r, y1, z + r))
    rollers = {}
    for name, x in (("Drive_Roller", front), ("Idler_Roller", rear)):
        p0, p1 = (x, -half + plate_t, z), (x, half - plate_t, z)
        rollers[name] = (p0, p1, r)
        boxes[name] = ((x - r, p0[1], z - r), (x + r, p1[1], z + r))

    base = params.plate_top_z(v)
    knee = belt[0][2] - p("Support_Belt_Clearance")
    top = z + r
    span, width = p("Support_Span"), p("Support_Upright_Width")
    support_cx = p("Support_Center_X")
    x0, x1 = support_cx - span / 2, support_cx + span / 2
    base_half = p("Support_Base_Half_Width")
    bar_top = base + p("Support_Bar_Height")
    if not (base < knee < top and base < bar_top < top and
            2 * width < span and rear <= x0 < x1 <= front and base_half < half):
        raise ValueError("conveyor: invalid support height, span, opening or inward lean")
    support_ranges = [(x0, x1, base, bar_top),
                      (x0, x0 + width, bar_top, top), (x1 - width, x1, bar_top, top)]
    profile = [(base, base_half)]
    if scan is not None:
        if not all(math.isfinite(value) for value in scan):
            raise ValueError("conveyor: scan must be finite: " + repr(scan))
        low = scan[2] + p("Support_Scan_Bar_Offset") - p("Support_Scan_Bar_Height") / 2
        high = low + p("Support_Scan_Bar_Height")
        margin = p("Support_Scan_Bar_Margin")
        if min(scan[2] - low, high - scan[2]) < margin:
            raise ValueError("conveyor: scan Z %.3f needs margin >= %.3f to bar edges %.3f..%.3f" %
                             (scan[2], margin, low, high))
        if low < bar_top or high > top:
            raise ValueError("conveyor: scan-bar Z %.3f..%.3f overlaps bottom bar %.3f..%.3f "
                             "or exceeds upright top %.3f" % (low, high, base, bar_top, top))
        scan_half = p("Support_Scan_Bar_Half_Width")
        if not (high < knee and base_half < scan_half < half):
            raise ValueError("conveyor: scan-bar top Z %.3f must be below knee Z %.3f and its "
                             "inner |Y| %.3f must be between %.3f and %.3f" %
                             (high, knee, scan_half, base_half, half))
        profile.extend([(low, scan_half), (high, scan_half)])
        if low > bar_top:  # Solid web: no open slot between the bottom bar and the scan-bar.
            support_ranges.append((x0, x1, bar_top, low))
        support_ranges.append((x0, x1, low, high))
    profile.extend([(knee, half), (top, half)])
    supports = {}
    for side, sign in (("L", 1), ("R", -1)):
        pieces = []
        # Bottom bar first so each subsequently joined upright has a seat.
        for xa, xb, low, high in support_ranges:
            for (z0, y0), (z1, y1) in zip(profile, profile[1:]):
                za, zb = max(low, z0), min(high, z1)
                if za >= zb:
                    continue
                inner = [y0 + (y1 - y0) * (zz - z0) / (z1 - z0) for zz in (za, zb)]
                ya, yb = [sorted((sign * yy, sign * (yy + p("Support_Thickness"))))
                          for yy in inner]
                section = [(ya[0], za), (ya[1], za), (yb[1], zb), (yb[0], zb)]
                piece = dict(x=(xa, xb), section=section)
                piece["box"] = ((xa, min(ya + yb), za), (xb, max(ya + yb), zb))
                for key, bb in (keepouts or {}).items():
                    if key.startswith(("WHEEL_", "MOTOR_")) and _support_hits(piece, bb):
                        raise ValueError("conveyor: Support_%s intersects keepout %s: %s" %
                                         (side, key, repr(bb)))
                pieces.append(piece)
        supports["Support_" + side] = pieces
        boxes["Support_" + side] = _envelope([piece["box"] for piece in pieces])

    for name, x, length, height, depth in (
            ("Bearing_Block", rear, p("Bearing_Length"), p("Bearing_Height"), p("Bearing_Depth")),
            ("Tensioner", front - p("Tensioner_Offset_X"), p("Tensioner_Length"),
             p("Tensioner_Height"), p("Tensioner_Depth"))):
        boxes[name] = ((x - length / 2, -half - depth, z - height / 2),
                       (x + length / 2, -half, z + height / 2))
    mr = p("Motor_Radius")
    motor = ((front, -half - p("Motor_Length"), z), (front, -half, z), mr)
    boxes["Belt_Motor"] = ((front - mr, motor[0][1], z - mr), (front + mr, -half, z + mr))
    plan = dict(dimensions=dimensions, boxes=boxes, end_x=(rear, front), axis_z=z,
                plate_radius=r, outer_radius=outer_r, plates=plates, rollers=rollers,
                supports=supports, motor=motor, bbox=_envelope(list(boxes.values())),
                top_center=(cx, 0, top_z), top_z=top_z, raise_mm=raise_mm)
    plan["scan_blocked"] = _scan_blocked(plan, scan) if scan is not None else []
    return plan


def _finish(body, name, rgb):
    body.name = name
    util.tag(body, "status", "PRELIMINARY")
    util.color(body, rgb, "Conveyor_%d_%d_%d" % rgb)


def _stadium(comp, plan, radius, y0, distance, name, inner_radius=None):
    sk = util.sketch(comp, "XZ", name=name + "_Profile")
    centres = [(x, 0, plan["axis_z"]) for x in plan["end_x"]]
    util.slot(sk, *centres, 2 * radius)
    if inner_radius is not None:
        util.slot(sk, *centres, 2 * inner_radius)
    ny = util.sketch_normal(sk).y
    return util.extrude(comp, util.outer_profile(sk), distance, start=y0 * ny,
                        negative=ny < 0, name=name).bodies.item(0)


def _lidar_top(ctx):
    if "LIDAR_TURRET_TOP" in ctx.anchors:
        return ctx.anchors["LIDAR_TURRET_TOP"]["p"][2]
    tops = []
    mount = ctx.occ.get("07_LiDAR_AsBuilt")
    if mount is not None:
        for occ in [mount] + list(mount.component.allOccurrences):
            tops.extend(body.boundingBox.maxPoint.z * 10
                        for body in occ.component.bRepBodies)
    return max(tops) if tops else None


def _lidar_scan(ctx):
    if "LIDAR_SCAN_PLANE" in ctx.anchors:
        return tuple(ctx.anchors["LIDAR_SCAN_PLANE"]["p"])
    mount = ctx.occ.get("07_LiDAR_AsBuilt")
    if mount is not None:
        for occ in [mount] + list(mount.component.allOccurrences):
            for body in occ.component.bRepBodies:
                if body.name == "LDS02RR_Body1":
                    bb = body.boundingBox
                    above_base = ctx.v.get("UNVERIFIED_Lidar_AsBuilt_Scan_Plane_Above_Base", 6)
                    # Nominal native turret top = 19 mm above STEP base top.
                    return ((bb.minPoint.x + bb.maxPoint.x) * 5,
                            (bb.minPoint.y + bb.maxPoint.y) * 5,
                            bb.maxPoint.z * 10 - (19.0 - above_base))
    return None


def _clearance_notes(ctx, plan, lidar_top):
    bottom = plan["boxes"]["Belt_Envelope"][0][2]
    if lidar_top is None:
        ctx.note("Conveyor: LiDAR turret top unavailable; clearance is unverified.")
    elif plan["raise_mm"] > 0:
        ctx.note("Conveyor raised by %.3f mm: Top_Z %.3f -> %.3f to keep >= %.3f mm above LiDAR turret "
                 "top %.3f; adjust the real robot" %
                 (plan["raise_mm"], ctx.v["UNVERIFIED_Conveyor_Top_Z"], plan["top_z"],
                  ctx.v["UNVERIFIED_Conveyor_Lidar_Clearance"], lidar_top))
    if "HUB_BODY" in ctx.keepouts:
        hub_top = ctx.keepouts["HUB_BODY"][1][2]
        if bottom < hub_top + 2:
            ctx.note("CONFLICT: conveyor belt return bottom Z=%.3f mm; HUB_BODY top Z=%.3f mm; "
                     "gap=%.3f mm, requires >=2 mm." % (bottom, hub_top, bottom - hub_top))


def build(ctx):
    lidar_top = _lidar_top(ctx)
    scan = _lidar_scan(ctx)
    plan = layout(ctx.v, ctx.keepouts, lidar_top, scan)
    if scan is None:
        ctx.note("Conveyor: LiDAR scan plane unavailable; built without scan-bars or ray check.")
    else:
        ctx.note("LiDAR rays blocked by conveyor (including support scan-bars): %s deg; "
                 "front -90..90 deg clear at Z %.3f mm, 360 rays, 2000 mm range." %
                 (_scan_sectors(plan["scan_blocked"]), scan[2]))
    _clearance_notes(ctx, plan, lidar_top)
    root = ctx.add(None, "08_Conveyor")
    frame = ctx.add(root, "Conveyor_Frame").component
    belt = ctx.add(root, "Conveyor_Belt").component
    rollers = ctx.add(root, "Conveyor_Rollers").component
    supports = ctx.add(root, "Conveyor_Supports").component
    hardware = ctx.add(root, "Conveyor_Hardware").component
    white, yellow, orange, grey = (240, 240, 230), (245, 210, 25), (240, 95, 20), (130, 135, 140)
    for name, (y0, _) in plan["plates"].items():
        body = _stadium(frame, plan, plan["plate_radius"], y0,
                        "UNVERIFIED_Conveyor_Plate_Thickness", name)
        _finish(body, name, white)
    body = _stadium(belt, plan, plan["outer_radius"], plan["boxes"]["Belt_Envelope"][0][1],
                    "UNVERIFIED_Conveyor_Belt_Width", "Belt_Envelope", plan["plate_radius"])
    _finish(body, "Belt_Envelope", yellow)
    for name, (p0, p1, radius) in plan["rollers"].items():
        _finish(util.cylinder(rollers, p0, p1, radius, name=name).bodies.item(0), name, white)
    for name, pieces in plan["supports"].items():
        body = None
        for piece in pieces:
            sk = util.sketch(supports, "YZ", name=name + "_Section")
            util.polyline(sk, [(0, y, z) for y, z in piece["section"]])
            nx = util.sketch_normal(sk).x
            xa, xb = piece["x"]
            feat = util.extrude(supports, sk.profiles.item(0), (xb - xa) * nx, start=xa * nx,
                                op="join" if body else "new", participants=[body] if body else None)
            if body is None:
                body = feat.bodies.item(0)
        _finish(body, name, orange)
    for name, rgb in (("Bearing_Block", grey), ("Tensioner", orange)):
        _finish(util.box(hardware, *plan["boxes"][name], name=name).bodies.item(0), name, rgb)
    p0, p1, radius = plan["motor"]
    _finish(util.cylinder(hardware, p0, p1, radius, name="Belt_Motor").bodies.item(0), "Belt_Motor", orange)
    ctx.keepout("CONVEYOR", *plan["bbox"])
    ctx.anchor("CONVEYOR_TOP_CENTER", plan["top_center"], (0, 0, 1),
               "UNVERIFIED belt top surface centre; static conveyor envelope")
    ctx.note("Conveyor: PRELIMINARY smooth belt envelope, flat return, front drive motor on -Y/right. "
             "Lower support plates lean inward below the return; upper uprights stay outboard. "
             "No joints; measure all conveyor parameters and verify the LiDAR scan band in Fusion.")
