"""Image-derived Beam X chassis; dimensions marked UNVERIFIED need measurement.

The official assembly is inverted: its upward flanges face DOWN on the robot.
Actual motor bolts run along Y, through the side flange and plastic gearbox.
MOTOR_BOLT_* retain the requested top-of-web reference convention; use the
additional MOTOR_BOLT_AXIS_* anchors to cut the horizontal motor bores.
"""

import math

from . import params, util


# All entries here are guesses, including image-derived features' dimensions.
# Shared verified size/M3 dimensions and shared placeholders are NOT duplicated.
PARAMS = [
    ("UNVERIFIED_Chassis_Waist_Half_Width", 60.0, "mm", "UNVERIFIED", "Measure side-recess waist half-width in Y"),
    ("UNVERIFIED_Chassis_Waist_Half_Length", 22.0, "mm", "UNVERIFIED", "Measure straight waist half-length in X"),
    ("UNVERIFIED_Chassis_Shoulder_X", 38.0, "mm", "UNVERIFIED", "Measure X where sloping waist shoulders meet side flanges"),
    ("UNVERIFIED_Chassis_End_Recess_Depth", 19.0, "mm", "UNVERIFIED", "Measure depth of each shallow end recess along X"),
    ("UNVERIFIED_Chassis_End_Recess_Half_Width", 36.0, "mm", "UNVERIFIED", "Measure half-width of straight recessed end edge in Y"),
    ("UNVERIFIED_Chassis_Ear_Inner_Y", 48.0, "mm", "UNVERIFIED", "Measure Y at inner edge of corner ear"),
    ("UNVERIFIED_Chassis_Ear_Shoulder_Depth", 7.0, "mm", "UNVERIFIED", "Measure short ear-to-end-recess shoulder depth in X"),
    ("UNVERIFIED_Chassis_Flange_Depth", 22.0, "mm", "UNVERIFIED", "Measure flange depth below web underside; bends approximated sharp"),
    ("UNVERIFIED_Hole_Central_Diameter", 16.0, "mm", "UNVERIFIED", "Measure large central web aperture diameter"),
    ("UNVERIFIED_Hole_Grid_Diameter", 4.5, "mm", "UNVERIFIED", "Measure general-purpose web/flange perforation diameter"),
    ("UNVERIFIED_Hole_Grid_Pitch_X", 8.0, "mm", "UNVERIFIED", "Measure staggered web row pitch X; not official"),
    ("UNVERIFIED_Hole_Grid_Pitch_Y", 16.0, "mm", "UNVERIFIED", "Measure web column pitch Y; alternate rows offset half pitch"),
    ("UNVERIFIED_Hole_Grid_Extent_X", 96.0, "mm", "UNVERIFIED", "Measure outermost lattice row X from centre"),
    ("UNVERIFIED_Hole_Edge_Clearance", 2.0, "mm", "UNVERIFIED", "Measure minimum metal ligament at outline and neighbouring openings"),
    ("UNVERIFIED_Hole_Centre_Slot_Width", 4.5, "mm", "UNVERIFIED", "Measure width of six rounded slots around centre"),
    ("UNVERIFIED_Hole_Long_Slot_Length", 20.0, "mm", "UNVERIFIED", "Measure overall length of two longitudinal centre slots"),
    ("UNVERIFIED_Hole_Long_Slot_Offset_Y", 24.0, "mm", "UNVERIFIED", "Measure Y offset of longitudinal slot centres"),
    ("UNVERIFIED_Hole_Diagonal_Slot_Length", 16.0, "mm", "UNVERIFIED", "Measure overall diagonal-slot length"),
    ("UNVERIFIED_Hole_Diagonal_Slot_Centre_X", 20.0, "mm", "UNVERIFIED", "Measure diagonal-slot centre X offset"),
    ("UNVERIFIED_Hole_Diagonal_Slot_Centre_Y", 20.0, "mm", "UNVERIFIED", "Measure diagonal-slot centre Y offset"),
    ("UNVERIFIED_Hole_Ear_Slot_Length", 20.0, "mm", "UNVERIFIED", "Measure overall transverse ear slot length"),
    ("UNVERIFIED_Hole_Ear_Slot_Width", 4.5, "mm", "UNVERIFIED", "Measure transverse ear slot width"),
    ("UNVERIFIED_Hole_Ear_Slot_End_Inset", 7.5, "mm", "UNVERIFIED", "Measure ear slot centre inset from X end"),
    ("UNVERIFIED_Hole_Ear_Slot_Y", 64.0, "mm", "UNVERIFIED", "Measure ear slot centre Y offset"),
    ("UNVERIFIED_Hole_Hub_Diameter", 3.4, "mm", "UNVERIFIED", "Measure proposed hub/standoff clearance diameter and verify actual plate holes"),
    ("UNVERIFIED_Hole_Battery_Diameter", 3.4, "mm", "UNVERIFIED", "Measure holder mounting clearance diameter; retention not established"),
    ("UNVERIFIED_Hole_Battery_Spacing_X", 60.0, "mm", "UNVERIFIED", "Measure proposed battery/holder mounting pitch X"),
    ("UNVERIFIED_Hole_Battery_Spacing_Y", 50.0, "mm", "UNVERIFIED", "Measure proposed battery/holder mounting pitch Y"),
    ("UNVERIFIED_Hole_Motor_Clearance", 3.4, "mm", "UNVERIFIED", "Measure horizontal motor bolt clearance bore in flange and gearbox"),
    ("UNVERIFIED_Hole_Motor_First_Inboard_X", 10.0, "mm", "UNVERIFIED", "Measure first bolt X offset toward centre from wheel axle"),
    ("UNVERIFIED_Hole_Motor_Pitch_X", 14.0, "mm", "UNVERIFIED", "Measure spacing of two gearbox through-bolts along X"),
    ("UNVERIFIED_Hole_Motor_Above_Axle_Z", 5.0, "mm", "UNVERIFIED", "Measure motor bolt height above wheel/shaft axis"),
    ("UNVERIFIED_Hole_Shaft_Clearance", 10.0, "mm", "UNVERIFIED", "Measure large shaft/boss clearance opening in side flange"),
    ("UNVERIFIED_Hole_Flange_Row_Pitch", 12.0, "mm", "UNVERIFIED", "Measure vertical pitch of flange general-purpose hole rows"),
    ("UNVERIFIED_Hole_Flange_Top_Inset", 5.0, "mm", "UNVERIFIED", "Measure upper flange perforation row below web underside"),
    ("UNVERIFIED_Hole_Flange_First_X", 51.0, "mm", "UNVERIFIED", "Measure first flange general-purpose column X offset"),
    ("UNVERIFIED_Hole_Flange_Last_X", 107.0, "mm", "UNVERIFIED", "Measure last flange general-purpose column X offset"),
    ("UNVERIFIED_Hole_Flange_Slot_X", 107.0, "mm", "UNVERIFIED", "Measure flange end slot X offset"),
    ("UNVERIFIED_Hole_Flange_Slot_Length", 9.0, "mm", "UNVERIFIED", "Measure overall vertical slot length in flange"),
    ("UNVERIFIED_Hole_Flange_Slot_Width", 3.4, "mm", "UNVERIFIED", "Measure flange end slot width"),
    ("UNVERIFIED_Chassis_Motor_Grip_Y", 18.0, "mm", "UNVERIFIED", "Measure gearbox clamped thickness along Y; 25 mm bolt cannot clamp 65 mm motor length"),
    ("UNVERIFIED_Chassis_Bolt_Head_Diameter", 5.5, "mm", "UNVERIFIED", "Measure actual M3 bolt head diameter/type"),
    ("UNVERIFIED_Chassis_Bolt_Head_Height", 2.0, "mm", "UNVERIFIED", "Measure actual M3 bolt head height"),
    ("UNVERIFIED_Chassis_Nut_Across_Flats", 5.5, "mm", "UNVERIFIED", "Nominal ISO M3 AF 5.5 per brief; measure supplied locking nut"),
    ("UNVERIFIED_Chassis_Nyloc_Height", 4.0, "mm", "UNVERIFIED", "Measure locking nut total height including nylon collar"),
]


def _segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _inside(p, outline):
    inside = False
    for a, b in zip(outline, outline[1:] + outline[:1]):
        if (a[1] > p[1]) != (b[1] > p[1]):
            if p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
                inside = not inside
    return inside


def _fits(p, radius, outline, circles, slots, ligament):
    """Keep all inner loops disjoint; clip lattice near actual outline/openings."""
    if not _inside(p, outline):
        return False
    if any(_segment_distance(p, a, b) <= radius + ligament
           for a, b in zip(outline, outline[1:] + outline[:1])):
        return False
    if any(math.dist(p, c) <= radius + r + ligament for c, r in circles):
        return False
    return not any(_segment_distance(p, a, b) <= radius + r + ligament for a, b, r in slots)


def _outline(v):
    x, y = v["Chassis_Length"] / 2, v["Chassis_Width"] / 2
    wx, wy = v["UNVERIFIED_Chassis_Waist_Half_Length"], v["UNVERIFIED_Chassis_Waist_Half_Width"]
    sh = v["UNVERIFIED_Chassis_Shoulder_X"]
    end = x - v["UNVERIFIED_Chassis_End_Recess_Depth"]
    ew = v["UNVERIFIED_Chassis_End_Recess_Half_Width"]
    ey = v["UNVERIFIED_Chassis_Ear_Inner_Y"]
    ex = x - v["UNVERIFIED_Chassis_Ear_Shoulder_Depth"]
    return [(-x, -y), (-sh, -y), (-wx, -wy), (wx, -wy), (sh, -y),
            (x, -y), (x, -ey), (ex, -ey), (end, -ew), (end, ew),
            (ex, ey), (x, ey), (x, y), (sh, y), (wx, wy), (-wx, wy),
            (-sh, y), (-x, y), (-x, ey), (-ex, ey), (-end, ew),
            (-end, -ew), (-ex, -ey), (-x, -ey)]


def _web_slots(v):
    slots = []
    r = v["UNVERIFIED_Hole_Centre_Slot_Width"] / 2
    h = v["UNVERIFIED_Hole_Long_Slot_Length"] / 2 - r
    for sy in (-1, 1):
        y = sy * v["UNVERIFIED_Hole_Long_Slot_Offset_Y"]
        slots.append(((-h, y), (h, y), r))
    h = (v["UNVERIFIED_Hole_Diagonal_Slot_Length"] / 2 - r) / math.sqrt(2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * v["UNVERIFIED_Hole_Diagonal_Slot_Centre_X"], sy * v["UNVERIFIED_Hole_Diagonal_Slot_Centre_Y"]
            slots.append(((x - sx * h, y - sy * h), (x + sx * h, y + sy * h), r))
    r = v["UNVERIFIED_Hole_Ear_Slot_Width"] / 2
    h = v["UNVERIFIED_Hole_Ear_Slot_Length"] / 2 - r
    for sx in (-1, 1):
        for sy in (-1, 1):
            x = sx * (v["Chassis_Length"] / 2 - v["UNVERIFIED_Hole_Ear_Slot_End_Inset"])
            y = sy * v["UNVERIFIED_Hole_Ear_Slot_Y"]
            slots.append(((x, y - h), (x, y + h), r))
    return slots


def _mount_holes(v):
    hx, hy, _ = params.hub_center(v)
    bx, by, _ = params.battery_center(v)
    holes = []
    for label, x, y, px, py, diameter in (
        ("HUB_HOLE", hx, hy, v["UNVERIFIED_Hub_Hole_Spacing_X"], v["UNVERIFIED_Hub_Hole_Spacing_Y"], v["UNVERIFIED_Hole_Hub_Diameter"]),
        ("BATTERY_HOLE", bx, by, v["UNVERIFIED_Hole_Battery_Spacing_X"], v["UNVERIFIED_Hole_Battery_Spacing_Y"], v["UNVERIFIED_Hole_Battery_Diameter"]),
    ):
        # Stable numbering: (-X,-Y), (-X,+Y), (+X,-Y), (+X,+Y).
        for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)), 1):
            holes.append((f"{label}_{i}", (x + sx * px / 2, y + sy * py / 2), diameter / 2))
    return holes


def _mark_circle(sk, p, radius):
    curve = util.circle(sk, p, radius)
    curve.isConstruction = True


def _reference_sketch(comp, base, name, coordinate):
    """Place inspection circles on the real web/flange surface, not at origin."""
    plane = util.base_plane(comp, base)
    normal = plane.geometry.normal
    offset = coordinate * (normal.z if base == "XY" else normal.y)
    pin = comp.constructionPlanes.createInput()
    if not pin.setByOffset(plane, util.vin(offset)):
        raise RuntimeError(f"Cannot create reference plane for {name}")
    shifted = comp.constructionPlanes.add(pin)
    shifted.isLightBulbOn = False
    return util.sketch(comp, plane=shifted, name=name)


def _along_y(comp, sk, profile, y0, y1, **kwargs):
    normal_y = util.sketch_normal(sk).y
    return util.extrude(comp, profile, (y1 - y0) * normal_y,
                        start=y0 * normal_y, **kwargs)


def _fastener(comp, v, corner, i, axis):
    """One bolt body (head joined to shank) and one annular hex nut body."""
    x, y, z = axis
    sy = params.CORNERS[corner][1]
    length = v["Motor_Bolt_Length"]
    head = v["UNVERIFIED_Chassis_Bolt_Head_Height"]
    bolt = util.cylinder(comp, (x, y, z), (x, y - sy * length, z),
                         v["Motor_Bolt_Diameter"] / 2,
                         name=f"M3x25_{corner}_{i}").bodies.item(0)
    util.cylinder(comp, (x, y, z), (x, y + sy * head, z),
                  v["UNVERIFIED_Chassis_Bolt_Head_Diameter"] / 2,
                  op="join", participants=[bolt])
    bolt.name = f"M3x25_{corner}_{i}"
    ny = y - sy * (v["UNVERIFIED_Chassis_Thickness"] + v["UNVERIFIED_Chassis_Motor_Grip_Y"])
    sk = util.sketch(comp, "XZ", name=f"TECHNICAL_Nyloc_{corner}_{i}_Hex_And_Bore")
    radius = v["UNVERIFIED_Chassis_Nut_Across_Flats"] / math.sqrt(3)
    util.polyline(sk, [(x + radius * math.cos(k * math.pi / 3), 0,
                        z + radius * math.sin(k * math.pi / 3)) for k in range(6)])
    util.circle(sk, (x, 0, z), v["Motor_Bolt_Diameter"] / 2)
    nut = _along_y(comp, sk, util.outer_profile(sk), ny,
                   ny - sy * v["UNVERIFIED_Chassis_Nyloc_Height"],
                   name=f"M3_Locking_Nut_{corner}_{i}").bodies.item(0)
    for body in (bolt, nut):
        util.tag(body, "status", "PRELIMINARY")
        util.color(body, (165, 168, 174), "Chassis_Fastener_Silver")
    sk.isLightBulbOn = False


def build(ctx):
    v = ctx.v
    top = ctx.add(None, "01_Chassis")
    plate = ctx.add(top, "Beam_X_Main_Plate")
    mounting = ctx.add(top, "Mounting_Holes")
    fasteners = ctx.add(top, "Fasteners")
    comp = plate.component
    bottom, ztop = params.plate_bottom_z(v), params.plate_top_z(v)
    outline, slots = _outline(v), _web_slots(v)
    gap = v["UNVERIFIED_Hole_Edge_Clearance"]
    circles = [((0.0, 0.0), v["UNVERIFIED_Hole_Central_Diameter"] / 2)]
    technical = _mount_holes(v)
    # Fail clearly if edited proposed mounts fall into an existing opening.
    for name, p, r in technical:
        if not _fits(p, r, outline, circles, slots, 0.0):
            raise ValueError(f"{name} overlaps outline/opening; measure and revise mounting parameters")
        circles.append((p, r))
    general = []
    px, py = v["UNVERIFIED_Hole_Grid_Pitch_X"], v["UNVERIFIED_Hole_Grid_Pitch_Y"]
    rows = int(v["UNVERIFIED_Hole_Grid_Extent_X"] / px)
    cols = int(v["Chassis_Width"] / py)
    for row in range(-rows, rows + 1):
        count = cols if row % 2 == 0 else cols - 1
        for col in range(count):
            p = (row * px, (col - (count - 1) / 2) * py)
            r = v["UNVERIFIED_Hole_Grid_Diameter"] / 2
            if _fits(p, r, outline, circles, slots, gap):
                general.append((p, r))
                circles.append((p, r))
    sk = util.sketch(comp, "XY", name="Beam_X_Outline_TECHNICAL_Mounts_DECORATIVE_Lattice_And_Slots")
    util.polyline(sk, [(x, y, 0) for x, y in outline])
    for (x, y), r in circles:
        util.circle(sk, (x, y, 0), r)
    for a, b, r in slots:
        util.slot(sk, (*a, 0), (*b, 0), 2 * r)
    body = util.extrude(comp, util.outer_profile(sk), "UNVERIFIED_Chassis_Thickness",
                        start="UNVERIFIED_Plate_Bottom_Z", name="Beam_X_Web_And_Four_Bent_Flanges",
                        feature_name="Perforated_Beam_X_Web").bodies.item(0)
    sk.isLightBulbOn = False
    tech_sk = _reference_sketch(mounting.component, "XY", "TECHNICAL_Proposed_Hub_And_Battery_Holes", ztop)
    for name, (x, y), r in technical:
        _mark_circle(tech_sk, (x, y, ztop), r)
        ctx.anchor(name, (x, y, ztop), (0, 0, -1),
                   "UNVERIFIED proposed mounting hole, not an established official Beam X hole")
    dec_sk = _reference_sketch(mounting.component, "XY", "DECORATIVE_General_Purpose_Web_Perforations", ztop)
    for (x, y), r in general:
        _mark_circle(dec_sk, (x, y, ztop), r)
    for corner, (sx, sy, encoder, _, _) in params.CORNERS.items():
        wx, _, wz = params.wheel_center(v, corner)
        outside = sy * v["Chassis_Width"] / 2
        inside = outside - sy * v["UNVERIFIED_Chassis_Thickness"]
        x0, x1 = sorted((sx * v["UNVERIFIED_Chassis_Shoulder_X"], sx * v["Chassis_Length"] / 2))
        low = bottom - v["UNVERIFIED_Chassis_Flange_Depth"]
        foutline = [(x0, low), (x1, low), (x1, ztop), (x0, ztop)]
        zbolt = wz + v["UNVERIFIED_Hole_Motor_Above_Axle_Z"]
        axes = [(wx - sx * (v["UNVERIFIED_Hole_Motor_First_Inboard_X"] + i * v["UNVERIFIED_Hole_Motor_Pitch_X"]), outside, zbolt)
                for i in range(2)]
        fc = [((wx, wz), v["UNVERIFIED_Hole_Shaft_Clearance"] / 2)]
        fc += [((x, z), v["UNVERIFIED_Hole_Motor_Clearance"] / 2) for x, _, z in axes]
        sr = v["UNVERIFIED_Hole_Flange_Slot_Width"] / 2
        sh = v["UNVERIFIED_Hole_Flange_Slot_Length"] / 2 - sr
        fs = [((sx * v["UNVERIFIED_Hole_Flange_Slot_X"], wz - sh),
               (sx * v["UNVERIFIED_Hole_Flange_Slot_X"], wz + sh), sr)]
        for p, r in fc:
            if not _fits(p, r, foutline, [], [], 0.0):
                raise ValueError(f"{corner}: shaft or motor bore exceeds flange")
        fg = []
        columns = int((v["UNVERIFIED_Hole_Flange_Last_X"] - v["UNVERIFIED_Hole_Flange_First_X"]) / px) + 1
        for row in range(2):
            for col in range(columns):
                p = (sx * (v["UNVERIFIED_Hole_Flange_First_X"] + col * px),
                     bottom - v["UNVERIFIED_Hole_Flange_Top_Inset"] - row * v["UNVERIFIED_Hole_Flange_Row_Pitch"])
                r = v["UNVERIFIED_Hole_Grid_Diameter"] / 2
                if _fits(p, r, foutline, fc, fs, gap):
                    fc.append((p, r))
                    fg.append((p, r))
        fsk = util.sketch(comp, "XZ", name=f"Flange_{corner}_TECHNICAL_Motor_Shaft_DECORATIVE_Holes")
        util.polyline(fsk, [(x, 0, z) for x, z in foutline])
        for (x, z), r in fc:
            util.circle(fsk, (x, 0, z), r)
        for a, b, r in fs:
            util.slot(fsk, (a[0], 0, a[1]), (b[0], 0, b[1]), 2 * r)
        _along_y(comp, fsk, util.outer_profile(fsk), outside, inside,
                 op="join", participants=[body], feature_name=f"Sharp_Bend_Flange_{corner}")
        fsk.isLightBulbOn = False
        ref = _reference_sketch(mounting.component, "XZ", f"TECHNICAL_{corner}_Horizontal_Motor_And_Shaft_Axes", outside)
        for (x, z), r in fc[:3]:
            _mark_circle(ref, (x, outside, z), r)
        dref = _reference_sketch(mounting.component, "XZ", f"DECORATIVE_{corner}_General_Purpose_Flange_Perforations", outside)
        for (x, z), r in fg:
            _mark_circle(dref, (x, outside, z), r)
        dref.isLightBulbOn = False
        for i, axis in enumerate(axes, 1):
            x, y, z = axis
            ctx.anchor(f"MOTOR_BOLT_{corner}_{i}", (x, (outside + inside) / 2, ztop), (0, 0, -1),
                       f"Top reference ONLY; actual horizontal bore is MOTOR_BOLT_AXIS_{corner}_{i}; no vertical web bore")
            ctx.anchor(f"MOTOR_BOLT_AXIS_{corner}_{i}", axis, (0, -sy, 0),
                       "UNVERIFIED horizontal through-gearbox bolt enters outside flange; drive must cut matching Y bore")
            # Complete four-motor installation: two through-bolts per motor.
            _fastener(fasteners.component, v, corner, i, axis)
        ctx.anchor(f"MOTOR_FLANGE_INBOARD_{corner}", (wx, inside, bottom), (0, -sy, 0),
                   "Gearbox outboard face mates here; top flush web underside; clamp thickness UNVERIFIED_Chassis_Motor_Grip_Y")
        ctx.anchor(f"MOTOR_FLANGE_SHAFT_{corner}", (wx, outside, wz), (0, sy, 0),
                   "Shaft aperture centre on flange outer surface; wheel centre from shared profile")
        ref.isLightBulbOn = False
    body.name = "Beam_X_Web_And_Four_Bent_Flanges"
    util.tag(body, "status", "PRELIMINARY")
    util.tag(body, "shape_evidence", "IMAGE_DERIVED: official Beam X top/oblique views; sharp bends approximate sheet metal")
    util.color(body, (38, 39, 42), "OhStem_Beam_X_Dark_Frame")
    ctx.occ["Beam_X_Main_Plate"].isGrounded = True
    util.rigid(fasteners, plate, "Rigid_Motor_Fasteners_To_Beam_X")
    tech_sk.isLightBulbOn = False
    dec_sk.isLightBulbOn = False
    ctx.anchor("PLATE_TOP_CENTER", (0, 0, ztop), (0, 0, 1), "Datum at central aperture centre, not solid material")
    ctx.anchor("BATTERY_ZONE", params.battery_center(v), (0, 0, 1), "UNVERIFIED shared proposed battery centre; actual retention unknown")
    ctx.note("Chassis: horizontal Y motor bolts through downturned flanges; MOTOR_BOLT_* are top projections only. Drive must use MOTOR_BOLT_AXIS_* for actual bores.")
    ctx.note("Chassis: eight M3x25 bolts/eight nuts complete all four motors; rear four are verified step-1 hardware and front repetition is IMAGE_DERIVED from assembly completion.")
    ctx.note("Chassis: hub/battery holes are proposed, not official positions. Lattice clips around these and central slots. All outline/hole/bend dimensions except catalogue envelope need measurement; rebuild after parameter edits.")
