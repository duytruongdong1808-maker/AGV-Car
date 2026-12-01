"""Older blue/black ORC K2 drive, in REP-103 world millimetres.

Rebuild after changing dimensions. No measured motor/roller drawing exists:
all new dimensions, including photo-counted rollers, remain UNVERIFIED.
The motor length is along X; its transverse output shaft is along world Y.
"""

import math

from . import params, util


PARAMS = [
    ("UNVERIFIED_Motor_Gearbox_Length", 38.0, "mm", "UNVERIFIED", "Measure plastic gearbox length along motor X; included in shared body length"),
    ("UNVERIFIED_Motor_Shaft_End_Offset", 10.0, "mm", "UNVERIFIED", "Measure output shaft X offset from gearbox end away from waist"),
    ("UNVERIFIED_Motor_Shaft_Top_Offset", 15.0, "mm", "UNVERIFIED", "Measure shaft centre below gearbox top; must equal plate underside minus wheel axle height"),
    ("UNVERIFIED_Motor_Can_Diameter", 16.0, "mm", "UNVERIFIED", "Measure DC motor can diameter inside black shroud"),
    ("UNVERIFIED_Motor_Shroud_Length", 14.0, "mm", "UNVERIFIED", "Measure black shroud length at motor tail, excluding rear encoder enclosure"),
    ("UNVERIFIED_Motor_Shroud_Wall", 1.0, "mm", "UNVERIFIED", "Measure shroud end cap thickness"),
    ("UNVERIFIED_Motor_Nut_Relief_Radius", 3.4, "mm", "UNVERIFIED", "Confirm existence and measure inboard nut pockets; provisional relief reconciles 22 mm body with chassis 18 mm bolt grip"),
    ("UNVERIFIED_Drive_Fit_Clearance", 0.15, "mm", "UNVERIFIED", "Measure radial sliding clearance for shaft, hub socket, motor can and reliefs"),
    ("UNVERIFIED_Drive_Cut_Overrun", 0.5, "mm", "UNVERIFIED", "Modelling cut extension beyond faces; check against small physical details"),
    ("UNVERIFIED_Drive_Shaft_Length", 20.0, "mm", "UNVERIFIED", "Measure exposed output shaft length outward from gearbox side face"),
    ("UNVERIFIED_Drive_Shaft_Across_Flats", 4.0, "mm", "UNVERIFIED", "Measure opposed flats on old blue/black motor output, not GA25 single-D"),
    ("UNVERIFIED_Drive_Shaft_Axial_Bore", 2.0, "mm", "UNVERIFIED", "Measure axial shaft retention bore diameter; threads omitted"),
    ("UNVERIFIED_Drive_Shaft_Bore_Depth", 4.0, "mm", "UNVERIFIED", "Measure axial retention bore depth from shaft tip"),
    ("UNVERIFIED_Drive_Coupler_Diameter", 10.0, "mm", "UNVERIFIED", "Measure broad black plastic coupler collar diameter"),
    ("UNVERIFIED_Drive_Coupler_Hex_AF", 8.0, "mm", "UNVERIFIED", "Measure external hex across flats on plastic wheel adapter"),
    ("UNVERIFIED_Drive_Coupler_Hex_Length", 4.0, "mm", "UNVERIFIED", "Measure hex section axial length, included in shared coupler length"),
    ("UNVERIFIED_Drive_Coupler_Engagement", 4.0, "mm", "UNVERIFIED", "Measure coupler penetration into inboard wheel hub face"),
    ("UNVERIFIED_Drive_Coupler_Socket_Depth", 8.0, "mm", "UNVERIFIED", "Measure blind double-D socket depth from gearbox-facing collar end"),
    ("UNVERIFIED_Drive_Terminal_Length", 2.0, "mm", "UNVERIFIED", "Measure motor solder-tab projection at tail"),
    ("UNVERIFIED_Drive_Terminal_Width", 2.0, "mm", "UNVERIFIED", "Measure solder-tab width"),
    ("UNVERIFIED_Drive_Terminal_Thickness", 0.5, "mm", "UNVERIFIED", "Measure solder-tab thickness"),
    ("UNVERIFIED_Drive_Terminal_Pitch", 5.0, "mm", "UNVERIFIED", "Measure two motor terminal centre spacing"),
    ("UNVERIFIED_Drive_Encoder_Length", 12.0, "mm", "UNVERIFIED", "Measure black encoder enclosure length beyond shared motor body"),
    ("UNVERIFIED_Drive_Encoder_Wall", 1.0, "mm", "UNVERIFIED", "Measure encoder enclosure wall; internal shape is unknown"),
    ("UNVERIFIED_Drive_Encoder_PCB_Thickness", 1.0, "mm", "UNVERIFIED", "Measure hidden Hall PCB thickness and location; provisional internal board"),
    ("UNVERIFIED_Drive_Encoder_Disc_Diameter", 8.0, "mm", "UNVERIFIED", "Measure hidden Hall magnet/disc diameter; not a slotted optical encoder"),
    ("UNVERIFIED_Drive_Encoder_Disc_Thickness", 1.0, "mm", "UNVERIFIED", "Measure hidden Hall magnet/disc axial thickness"),
    ("UNVERIFIED_Drive_Encoder_Connector_Length", 4.0, "mm", "UNVERIFIED", "Measure white six-pin socket projection and confirm tailward opening direction"),
    ("UNVERIFIED_Drive_Encoder_Connector_Width", 14.0, "mm", "UNVERIFIED", "Measure six-pin socket outside width across motor Y"),
    ("UNVERIFIED_Drive_Encoder_Connector_Height", 5.0, "mm", "UNVERIFIED", "Measure white socket outside height"),
    ("UNVERIFIED_Drive_Encoder_Connector_Wall", 0.6, "mm", "UNVERIFIED", "Measure six-pin socket wall and base thickness"),
    ("UNVERIFIED_Drive_Encoder_Pin_Pitch", 2.0, "mm", "UNVERIFIED", "Confirm physical six-pin pitch and connector view; official title says 6P 2.0 mm"),
    ("UNVERIFIED_Roller_Count", 9, "", "UNVERIFIED", "Nine stations counted in official wheel close-up; count actual wheel"),
    ("UNVERIFIED_Roller_Angle", 45.0, "deg", "UNVERIFIED", "Measure roller axis angle to world Y; nominal 45 degrees is not a published dimension"),
    ("UNVERIFIED_Drive_Roller_Length", 32.0, "mm", "UNVERIFIED", "Measure rubber barrel length along inclined roller axle"),
    ("UNVERIFIED_Drive_Roller_Radius", 6.0, "mm", "UNVERIFIED", "Measure barrel middle radius; arc chosen to remain inside nominal wheel envelope"),
    ("UNVERIFIED_Drive_Roller_Axle_Diameter", 1.2, "mm", "UNVERIFIED", "Measure metal roller axle diameter"),
    ("UNVERIFIED_Drive_Roller_Bush_Diameter", 2.6, "mm", "UNVERIFIED", "Measure light-coloured roller end bush diameter"),
    ("UNVERIFIED_Drive_Roller_Bush_Length", 0.8, "mm", "UNVERIFIED", "Measure roller end bush axial length"),
    ("UNVERIFIED_Drive_Roller_End_Clearance", 0.2, "mm", "UNVERIFIED", "Measure rubber-to-bush axial clearance"),
    ("UNVERIFIED_Drive_Rim_Thickness", 3.5, "mm", "UNVERIFIED", "Measure red wheel side frame thickness, outer faces span shared wheel width"),
    ("UNVERIFIED_Drive_Rim_Inner_Radius", 17.0, "mm", "UNVERIFIED", "Measure red side frame opening around black spoke insert"),
    ("UNVERIFIED_Drive_Rim_Base_Radius", 21.0, "mm", "UNVERIFIED", "Measure scallop root radius on red side frame"),
    ("UNVERIFIED_Drive_Rim_Tip_Clearance", 0.1, "mm", "UNVERIFIED", "Measure red frame tip setback from nominal rubber contact radius"),
    ("UNVERIFIED_Drive_Axle_Seat_Engagement", 0.1, "mm", "UNVERIFIED", "Measure nominal axle contact penetration into red side frame"),
    ("UNVERIFIED_Drive_Hub_Radius", 8.0, "mm", "UNVERIFIED", "Measure centre hub sleeve outside radius"),
    ("UNVERIFIED_Drive_Hub_Insert_Thickness", 2.0, "mm", "UNVERIFIED", "Measure black spoke insert depth on each outer wheel face"),
    ("UNVERIFIED_Drive_Hub_Spoke_Count", 6, "", "UNVERIFIED", "Six black hub spokes approximated from photo; count actual hub"),
    ("UNVERIFIED_Drive_Hub_Screw_Diameter", 3.0, "mm", "UNVERIFIED", "Measure wheel axial retention screw clearance diameter"),
]


# Top roller axis u=(s*sin(a), cos(a), 0), with its Y component positive.
# Official top-view image agrees with the requested REP-103 X convention.
ROLLER_HANDEDNESS = {"FL": +1, "FR": -1, "RL": -1, "RR": +1}

BLUE = (27, 145, 207)
BLACK = (31, 33, 37)
RED = (225, 30, 46)
SILVER = (165, 169, 177)
WHITE = (225, 227, 224)
BRASS = (185, 145, 66)


def _point(c, axis, t):
    return tuple(c[i] + axis[i] * t for i in range(3))


def _body(feature):
    return feature.bodies.item(0)


def _contact_phase(comp, bodies, v, centre, name):
    """Set the odd-station wheel pose with one rubber crown at the ground.

    Rotate physical bodies, preserving identity occurrence transforms. Apply
    the same pose to the keyed motor output and coupler so both fits remain
    aligned. This is an assembly pose, not an asserted measured dimension.
    """
    count = int(v["UNVERIFIED_Roller_Count"])
    angle = math.pi/count if count % 2 else 0.0
    if angle:
        matrix = util.adsk.core.Matrix3D.create()
        if not matrix.setToRotation(angle,util.V3(0,1,0),util.P3(*centre)):
            raise RuntimeError("drive: cannot define wheel ground-contact pose")
        moves = comp.features.moveFeatures
        inp = moves.createInput2(util.collection(bodies))
        if not inp.defineAsFreeMove(matrix):
            raise RuntimeError("drive: cannot define keyed-body pose move")
        move = moves.add(inp)
        move.name = name
    return angle


def _finish(body, rgb, appearance, evidence):
    util.tag(body, "status", "PRELIMINARY")
    util.tag(body, "shape_evidence", evidence)
    util.color(body, rgb, appearance)
    return body


def _along_y(comp, sk, y0, y1, expression=None, **kwargs):
    """XZ sketch normals can be -Y; never assume the sign of that normal."""
    ny = util.sketch_normal(sk).y
    result = util.extrude(comp, util.outer_profile(sk),
                          expression if expression else abs(y1 - y0),
                          start=y0 * ny, negative=(y1 - y0) * ny < 0,
                          **kwargs)
    sk.isLightBulbOn = False
    return result


def _hex(sk, x, z, across_flats):
    r = across_flats / math.sqrt(3.0)
    util.polyline(sk, [(x + r * math.cos(i * math.pi / 3), 0,
                        z + r * math.sin(i * math.pi / 3)) for i in range(6)])


def _double_d(sk, x, z, radius, across_flats):
    """Two circular arcs joined by opposite flats in an XZ cross-section."""
    f = across_flats / 2.0
    dz = math.sqrt(radius * radius - f * f)
    lines = sk.sketchCurves.sketchLines
    left = lines.addByTwoPoints(util.sk_pt(sk, x - f, 0, z - dz),
                                util.sk_pt(sk, x - f, 0, z + dz))
    right = lines.addByTwoPoints(util.sk_pt(sk, x + f, 0, z + dz),
                                 util.sk_pt(sk, x + f, 0, z - dz))
    arcs = sk.sketchCurves.sketchArcs
    arcs.addByThreePoints(left.endSketchPoint, util.sk_pt(sk, x, 0, z + radius),
                          right.startSketchPoint)
    arcs.addByThreePoints(right.endSketchPoint, util.sk_pt(sk, x, 0, z - radius),
                          left.startSketchPoint)


def _intersects(a, b):
    return all(min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]) > 1e-7
               for i in range(3))


def _wheel_numbers(v):
    """Pure geometry, also used by host validation; angle values are radians."""
    r = params.wheel_radius(v)
    h = v["UNVERIFIED_Drive_Roller_Length"] / 2
    rc = r - v["UNVERIFIED_Drive_Roller_Radius"]
    a = v["UNVERIFIED_Roller_Angle"]  # Fusion stores even 'deg' parameters in radians.
    half_width = v["UNVERIFIED_Wheel_Width"] / 2
    inner = half_width - v["UNVERIFIED_Drive_Rim_Thickness"]
    seat = inner + v["UNVERIFIED_Drive_Axle_Seat_Engagement"]
    return r, h, rc, a, half_width, inner, seat


def _layouts(ctx):
    """Validate dimensions and assembly datums before creating any components."""
    v = ctx.v
    for name, _, _, _, _ in PARAMS:
        if not math.isfinite(v[name]) or v[name] <= 0:
            raise ValueError(f"drive: {name} must be finite and positive")
    for key in ("UNVERIFIED_Roller_Count", "UNVERIFIED_Drive_Hub_Spoke_Count"):
        if v[key] != int(v[key]) or v[key] < 3:
            raise ValueError(f"drive: {key} must be an integer >= 3")
    r, h, rc, a, hw, inner, seat = _wheel_numbers(v)
    fit = v["UNVERIFIED_Drive_Fit_Clearance"]
    axle_r = v["UNVERIFIED_Drive_Roller_Axle_Diameter"] / 2
    bush_r = v["UNVERIFIED_Drive_Roller_Bush_Diameter"] / 2
    hub_r = v["UNVERIFIED_Drive_Hub_Radius"]
    rim_r = v["UNVERIFIED_Drive_Rim_Inner_Radius"]
    root_r = v["UNVERIFIED_Drive_Rim_Base_Radius"]
    tip_r = r - v["UNVERIFIED_Drive_Rim_Tip_Clearance"]
    if not (0 < a < math.pi / 2 and 0 < h < r and 0 < rc < r):
        raise ValueError("drive: roller angle/profile cannot define a barrel")
    end_r = math.sqrt(r * r - h * h) - rc
    if end_r <= max(axle_r + fit, bush_r):
        raise ValueError("drive: barrel ends must enclose bore and end bushes")
    if not (0 < hub_r < rim_r < root_r < tip_r < r and inner > 0):
        raise ValueError("drive: invalid hub/rim radii or side frame thickness")
    if hub_r + fit >= rc - v["UNVERIFIED_Drive_Roller_Radius"]:
        raise ValueError("drive: roller would intersect central hub sleeve")
    if v["UNVERIFIED_Drive_Hub_Insert_Thickness"] > v["UNVERIFIED_Drive_Rim_Thickness"]:
        raise ValueError("drive: black face insert must stay within red frame slab")
    tmax = min(h, r * math.cos(a))
    roller_y = tmax * math.cos(a) + (math.sqrt(r * r - tmax * tmax) - rc) * math.sin(a)
    if roller_y + fit >= inner:
        raise ValueError("drive: rubber roller would intersect side frames")
    bush_end = h + v["UNVERIFIED_Drive_Roller_End_Clearance"] + v["UNVERIFIED_Drive_Roller_Bush_Length"]
    if bush_end * math.cos(a) + bush_r * math.sin(a) + fit >= inner:
        raise ValueError("drive: end bushes would intersect side frames")
    if math.hypot(rc, seat * math.tan(a)) + axle_r >= r:
        raise ValueError("drive: roller axle protrudes outside wheel diameter")
    if math.hypot(rc, bush_end * math.sin(a)) + bush_r >= r:
        raise ValueError("drive: end bush protrudes outside wheel diameter")
    if bush_end >= seat / math.cos(a):
        raise ValueError("drive: bush runs beyond axle seat")
    # Conservative sphere bound proves all patterned rubber barrels clear.
    count = int(v["UNVERIFIED_Roller_Count"])
    pitch = 2 * math.pi / count
    # A finite mesh of axis balls is conservative when inflated by half a step:
    # rho'(t) is bounded by h/sqrt(R^2-h^2), so every barrel section is covered.
    steps = 96
    dt = 2 * h / steps
    inflate = dt / 2 * (1 + h / math.sqrt(r * r - h * h))
    samples = [(-h + i * dt, math.sqrt(r * r - (-h + i * dt) ** 2) - rc)
               for i in range(steps + 1)]
    u = (math.sin(a), math.cos(a), 0)
    for station in range(1, count // 2 + 1):
        th = station * pitch
        ct, st = math.cos(th), math.sin(th)
        for t, rho in samples:
            p = (t * u[0], t * u[1], rc)
            for q, rhq in samples:
                other = (ct * q * u[0] + st * rc, q * u[1],
                         -st * q * u[0] + ct * rc)
                if math.dist(p, other) <= rho + rhq + 2 * inflate:
                    raise ValueError("drive: roller clearance cannot be proven; reduce radius/length or count")
    top = params.plate_bottom_z(v)
    if abs(top - r - v["UNVERIFIED_Motor_Shaft_Top_Offset"]) > 1e-6:
        raise ValueError("drive: shaft top offset must equal plate underside Z minus Wheel_Diameter/2")
    height = v["UNVERIFIED_Motor_Body_Height"]
    length = v["UNVERIFIED_Motor_Body_Length"]
    width = v["UNVERIFIED_Motor_Body_Width"]
    gear_len = v["UNVERIFIED_Motor_Gearbox_Length"]
    can_len = length - gear_len
    can_r = v["UNVERIFIED_Motor_Can_Diameter"] / 2
    if not (0 < v["UNVERIFIED_Motor_Shaft_End_Offset"] < gear_len < length):
        raise ValueError("drive: shaft end offset/gearbox/body lengths are inconsistent")
    if not (can_r + fit < min(width, height) / 2 and
            v["UNVERIFIED_Motor_Shroud_Wall"] < v["UNVERIFIED_Motor_Shroud_Length"] < can_len):
        raise ValueError("drive: motor can/shroud does not fit shared body envelope")
    shaft_r = v["UNVERIFIED_Shaft_Diameter"] / 2
    if not (0 < v["UNVERIFIED_Drive_Shaft_Across_Flats"] < 2 * shaft_r and
            v["UNVERIFIED_Drive_Shaft_Axial_Bore"] < v["UNVERIFIED_Drive_Shaft_Across_Flats"]):
        raise ValueError("drive: invalid double-D shaft or retention bore")
    if not shaft_r < min(top - r, r - (top - height)):
        raise ValueError("drive: output shaft falls outside gearbox height")
    if v["UNVERIFIED_Drive_Shaft_Bore_Depth"] >= v["UNVERIFIED_Drive_Shaft_Length"]:
        raise ValueError("drive: axial shaft bore depth exceeds shaft length")
    cl = v["UNVERIFIED_Coupler_Length"]
    hex_len = v["UNVERIFIED_Drive_Coupler_Hex_Length"]
    engage = v["UNVERIFIED_Drive_Coupler_Engagement"]
    socket = v["UNVERIFIED_Drive_Coupler_Socket_Depth"]
    if not (hex_len == engage and 0 < socket <= cl - hex_len and cl < hw):
        raise ValueError("drive: coupler hex length must equal hub engagement; socket must stop before hex")
    if v["UNVERIFIED_Drive_Coupler_Hex_AF"] / 2 <= shaft_r + fit:
        raise ValueError("drive: shaft socket leaves no coupler hex wall")
    if v["UNVERIFIED_Drive_Coupler_Hex_AF"] / math.sqrt(3) + fit >= hub_r:
        raise ValueError("drive: hex socket would break through hub sleeve")
    if v["UNVERIFIED_Drive_Coupler_Diameter"] / 2 <= shaft_r + fit:
        raise ValueError("drive: shaft socket would break through coupler collar")
    ew = v["UNVERIFIED_Drive_Encoder_Wall"]
    el = v["UNVERIFIED_Drive_Encoder_Length"]
    pcb_t = v["UNVERIFIED_Drive_Encoder_PCB_Thickness"]
    disc_t = v["UNVERIFIED_Drive_Encoder_Disc_Thickness"]
    disc_r = v["UNVERIFIED_Drive_Encoder_Disc_Diameter"] / 2
    cw = v["UNVERIFIED_Drive_Encoder_Connector_Width"]
    ch = v["UNVERIFIED_Drive_Encoder_Connector_Height"]
    sw = v["UNVERIFIED_Drive_Encoder_Connector_Wall"]
    conn_l = v["UNVERIFIED_Drive_Encoder_Connector_Length"]
    pin_r = v["UNVERIFIED_Drive_Terminal_Thickness"] / 2
    if not (4 * ew < min(width, height) and 0.7 * el + pcb_t < el - ew and
            ew < 0.4 * el and 0.4 * el + disc_t < 0.7 * el and
            disc_r + ew < min(width, height) / 2 and
            v["UNVERIFIED_Drive_Terminal_Length"] < 0.4 * el):
        raise ValueError("drive: concealed encoder board/disc/terminals do not fit enclosure")
    if not (2 * sw < min(cw, ch, conn_l) and cw < width - 2 * ew and ch < height - 2 * ew and
            2.5 * v["UNVERIFIED_Drive_Encoder_Pin_Pitch"] + pin_r < cw / 2 - sw and pin_r < ch / 2 - sw):
        raise ValueError("drive: six-pin connector, contacts or shell opening do not fit")
    if v["UNVERIFIED_Drive_Hub_Screw_Diameter"] / 2 >= hub_r:
        raise ValueError("drive: wheel screw bore exceeds hub radius")
    battery_c = params.battery_center(v)
    battery_h = [v["UNVERIFIED_Battery_" + key] / 2 for key in ("Length", "Width", "Height")]
    battery = (tuple(battery_c[i] - battery_h[i] for i in range(3)),
               tuple(battery_c[i] + battery_h[i] for i in range(3)))
    out = {}
    for corner, (sx, sy, encoder, _, _) in params.CORNERS.items():
        wc = params.wheel_center(v, corner)
        face = ctx.anchors[f"MOTOR_FLANGE_INBOARD_{corner}"]["p"][1]
        y0, y1 = sorted((face, face - sy * width))
        end = wc[0] + sx * v["UNVERIFIED_Motor_Shaft_End_Offset"]
        seam = end - sx * gear_len
        tail = end - sx * length
        far = tail - sx * (v["UNVERIFIED_Drive_Encoder_Length"] + v["UNVERIFIED_Drive_Encoder_Connector_Length"]
                          if encoder else v["UNVERIFIED_Drive_Terminal_Length"])
        bb = ((min(end, far), y0, top - height), (max(end, far), y1, top))
        if bb[0][2] <= 0 or _intersects(bb, battery):
            raise ValueError(f"drive: Motor_{corner} intersects ground or battery zone")
        wy = params.wheel_inner_y(v, corner)
        cstart = wy - sy * (cl - engage)
        cend = cstart + sy * cl
        shaft_tip = face + sy * v["UNVERIFIED_Drive_Shaft_Length"]
        penetration = sy * (shaft_tip - cstart)
        if not (fit < penetration < socket - fit and sy * (cstart - face) > 0 and sy * (wy - shaft_tip) > fit):
            raise ValueError(f"drive: {corner} shaft/coupler insertion or wheel clearance is invalid")
        gear_min, gear_max = sorted((end, seam))
        hole_r = v["UNVERIFIED_Hole_Motor_Clearance"] / 2
        relief_r = v["UNVERIFIED_Motor_Nut_Relief_Radius"]
        grip = v["UNVERIFIED_Chassis_Motor_Grip_Y"]
        if not (0 < grip <= width and relief_r > v["UNVERIFIED_Chassis_Nut_Across_Flats"] / math.sqrt(3)):
            raise ValueError("drive: invalid bolt grip or nut relief")
        for i in (1, 2):
            anchor = ctx.anchors[f"MOTOR_BOLT_AXIS_{corner}_{i}"]
            x, _, z = anchor["p"]
            if abs(abs(anchor["dir"][1]) - 1) > 1e-6 or abs(anchor["dir"][0]) + abs(anchor["dir"][2]) > 1e-6:
                raise ValueError(f"drive: {corner} bolt anchor must be horizontal Y")
            if not (gear_min + relief_r < x < gear_max - relief_r and
                    top - height + relief_r < z < top - relief_r and hole_r < relief_r):
                raise ValueError(f"drive: {corner} bolt/nut relief exceeds gearbox; reconcile chassis anchors")
        out[corner] = dict(wc=wc, sx=sx, sy=sy, encoder=encoder, face=face,
                           y0=y0, y1=y1, end=end, seam=seam, tail=tail, far=far,
                           bb=bb, cstart=cstart, cend=cend, shaft_tip=shaft_tip)
    for i, (c, d) in enumerate(out.items()):
        for other in list(out)[i + 1:]:
            if _intersects(d["bb"], out[other]["bb"]):
                raise ValueError(f"drive: Motor_{c} intersects Motor_{other}")
        for other in out:
            wc = out[other]["wc"]
            wheel_bb = ((wc[0] - r, wc[1] - hw, wc[2] - r),
                        (wc[0] + r, wc[1] + hw, wc[2] + r))
            if _intersects(d["bb"], wheel_bb):
                raise ValueError(f"drive: Motor_{c} intersects wheel envelope {other}")
    return out


def _motor(ctx, occ, corner, d):
    v, comp = ctx.v, occ.component
    sx, sy = d["sx"], d["sy"]
    x, _, z = d["wc"]
    top = params.plate_bottom_z(v)
    bottom = top - v["UNVERIFIED_Motor_Body_Height"]
    yc, zc = (d["y0"] + d["y1"]) / 2, (top + bottom) / 2
    fit, over = v["UNVERIFIED_Drive_Fit_Clearance"], v["UNVERIFIED_Drive_Cut_Overrun"]
    gearbox = _body(util.box(comp, (d["end"], d["y0"], bottom),
                             (d["seam"], d["y1"], top), name=f"{corner}_Plastic_Gearbox"))
    for i in (1, 2):
        ax, _, az = ctx.anchors[f"MOTOR_BOLT_AXIS_{corner}_{i}"]["p"]
        util.cylinder(comp, (ax, d["y0"] - over, az), (ax, d["y1"] + over, az),
                      v["UNVERIFIED_Hole_Motor_Clearance"] / 2, op="cut", participants=[gearbox])
        # Inboard nut pocket leaves the chassis author's proposed 18 mm grip.
        seat_y = d["face"] - sy * v["UNVERIFIED_Chassis_Motor_Grip_Y"]
        inside_y = d["face"] - sy * v["UNVERIFIED_Motor_Body_Width"]
        util.cylinder(comp, (ax, inside_y - sy * over, az), (ax, seat_y + sy * fit, az),
                      v["UNVERIFIED_Motor_Nut_Relief_Radius"], op="cut", participants=[gearbox])
    _finish(gearbox, BLACK if d["encoder"] else BLUE, "OhStem_Motor_Black" if d["encoder"] else "OhStem_Motor_Blue",
            "IMAGE_DERIVED rectangular TT/SK11S-style plastic gearbox; nut pockets UNVERIFIED")
    can_r = v["UNVERIFIED_Motor_Can_Diameter"] / 2
    cap = v["UNVERIFIED_Motor_Shroud_Wall"]
    can_start = d["tail"] + sx * cap
    can = _body(util.cylinder(comp, (can_start, yc, zc), (d["seam"], yc, zc), can_r,
                              name=f"{corner}_DC_Motor_Can"))
    _finish(can, SILVER, "Drive_Motor_Metal", "PRELIMINARY cylindrical can; concealed dimensions unknown")
    shroud = _body(util.box(comp, (d["tail"], d["y0"], bottom),
                            (d["tail"] + sx * v["UNVERIFIED_Motor_Shroud_Length"], d["y1"], top),
                            name=f"{corner}_Black_Motor_Shroud"))
    util.cylinder(comp, (can_start, yc, zc),
                  (d["tail"] + sx * (v["UNVERIFIED_Motor_Shroud_Length"] + over), yc, zc),
                  can_r + fit, op="cut", participants=[shroud])
    _finish(shroud, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED black tail shroud; squared outline simplified")
    sk = util.sketch(comp, "XZ", name=f"{corner}_Double_D_Output_Profile")
    _double_d(sk, x, z, v["UNVERIFIED_Shaft_Diameter"] / 2, v["UNVERIFIED_Drive_Shaft_Across_Flats"])
    shaft = _body(_along_y(comp, sk, d["face"], d["shaft_tip"],
                           "UNVERIFIED_Drive_Shaft_Length", name=f"{corner}_Metal_Double_D_Output_Shaft"))
    util.cylinder(comp, (x, d["shaft_tip"] - sy * v["UNVERIFIED_Drive_Shaft_Bore_Depth"], z),
                  (x, d["shaft_tip"] + sy * over, z), v["UNVERIFIED_Drive_Shaft_Axial_Bore"] / 2,
                  op="cut", participants=[shaft])
    _contact_phase(comp,[shaft],v,d["wc"],f"{corner}_Output_Shaft_Contact_Pose")
    _finish(shaft, SILVER, "Drive_Motor_Metal", "IMAGE_DERIVED opposed flats and axial bore; sizes UNVERIFIED")
    tab_l = v["UNVERIFIED_Drive_Terminal_Length"]
    tab_w = v["UNVERIFIED_Drive_Terminal_Width"]
    tab_t = v["UNVERIFIED_Drive_Terminal_Thickness"]
    for sign in (-1, 1):
        ty = yc + sign * v["UNVERIFIED_Drive_Terminal_Pitch"] / 2
        tab = _body(util.box(comp, (d["tail"], ty - tab_w / 2, zc - tab_t / 2),
                             (d["tail"] - sx * tab_l, ty + tab_w / 2, zc + tab_t / 2),
                             name=f"{corner}_Motor_Solder_Tab_{'A' if sign < 0 else 'B'}"))
        _finish(tab, BRASS, "Drive_Terminal_Brass", "PRELIMINARY tail power terminal; rear pair enclosed by encoder")
    if d["encoder"]:
        connector = _encoder(ctx, comp, corner, d, yc, zc, bottom, top)
        ctx.anchor(f"ENCODER_CONN_{corner}", connector, (-sx, 0, 0),
                   "UNVERIFIED tail-facing 6P socket; Hall AB; M-,GND,A,B,VCC,M+ per official pin diagram")
        term = connector
        note = "Power shares rear 6P encoder socket M-/M+; do not add a separate two-wire harness"
    else:
        term = (d["tail"] - sx * tab_l, yc, zc)
        note = "UNVERIFIED solder-tab/lead exit toward chassis waist; project M1/M2 mapping"
    ctx.anchor(f"MOTOR_TERM_{corner}", term, (-sx, 0, 0), note)
    ctx.keepout(f"MOTOR_{corner}", *d["bb"])
    util.tag(occ, "project_port", params.CORNERS[corner][3])
    util.rigid(occ, ctx.occ["Beam_X_Main_Plate"], f"J_Motor_{corner}_Fixed")


def _encoder(ctx, comp, corner, d, yc, zc, bottom, top):
    v, sx = ctx.v, d["sx"]
    wall = v["UNVERIFIED_Drive_Encoder_Wall"]
    length = v["UNVERIFIED_Drive_Encoder_Length"]
    near, far = d["tail"], d["tail"] - sx * length
    over = v["UNVERIFIED_Drive_Cut_Overrun"]
    enclosure = _body(util.box(comp, (near, d["y0"], bottom), (far, d["y1"], top),
                               name=f"{corner}_Hall_Encoder_Enclosure"))
    util.box(comp, (near - sx * wall, d["y0"] + wall, bottom + wall),
             (far + sx * wall, d["y1"] - wall, top - wall), op="cut", participants=[enclosure])
    # Leave actual passages for the can's two solder tabs through the near wall.
    fit = v["UNVERIFIED_Drive_Fit_Clearance"]
    for sign in (-1, 1):
        ty = yc + sign * v["UNVERIFIED_Drive_Terminal_Pitch"] / 2
        tw = v["UNVERIFIED_Drive_Terminal_Width"] / 2 + fit
        tt = v["UNVERIFIED_Drive_Terminal_Thickness"] / 2 + fit
        util.box(comp, (near + sx * over, ty - tw, zc - tt),
                 (near - sx * (wall + over), ty + tw, zc + tt), op="cut", participants=[enclosure])
    cw, ch = v["UNVERIFIED_Drive_Encoder_Connector_Width"], v["UNVERIFIED_Drive_Encoder_Connector_Height"]
    util.box(comp, (far + sx * (wall + over), yc - cw / 2, zc - ch / 2),
             (far - sx * over, yc + cw / 2, zc + ch / 2), op="cut", participants=[enclosure])
    _finish(enclosure, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED enclosed rear Hall encoder; no exposed optical disc")
    pcb_x = near - sx * length * 0.7
    pcb_t = v["UNVERIFIED_Drive_Encoder_PCB_Thickness"]
    pcb = _body(util.box(comp, (pcb_x, d["y0"] + 2 * wall, bottom + 2 * wall),
                         (pcb_x - sx * pcb_t, d["y1"] - 2 * wall, top - 2 * wall),
                         name=f"{corner}_UNVERIFIED_Hidden_Hall_PCB"))
    _finish(pcb, (31, 104, 66), "Drive_Encoder_PCB_Green", "UNVERIFIED hidden board shape/location; not official internal geometry")
    disc_x = near - sx * length * 0.4
    disc = _body(util.cylinder(comp, (disc_x, yc, zc),
                               (disc_x - sx * v["UNVERIFIED_Drive_Encoder_Disc_Thickness"], yc, zc),
                               v["UNVERIFIED_Drive_Encoder_Disc_Diameter"] / 2,
                               name=f"{corner}_UNVERIFIED_Hall_Magnet_Disc"))
    _finish(disc, BLACK, "OhStem_Motor_Black", "UNVERIFIED concealed Hall magnet/disc, solid not slotted")
    mouth_x = far - sx * v["UNVERIFIED_Drive_Encoder_Connector_Length"]
    socket = _body(util.box(comp, (far, yc - cw / 2, zc - ch / 2),
                            (mouth_x, yc + cw / 2, zc + ch / 2), name=f"{corner}_White_6P_Socket"))
    sw = v["UNVERIFIED_Drive_Encoder_Connector_Wall"]
    util.box(comp, (far - sx * sw, yc - cw / 2 + sw, zc - ch / 2 + sw),
             (mouth_x - sx * over, yc + cw / 2 - sw, zc + ch / 2 - sw),
             op="cut", participants=[socket])
    _finish(socket, WHITE, "Drive_Socket_White", "IMAGE_DERIVED white six-pin tail connector; insertion direction provisional")
    pin_r = v["UNVERIFIED_Drive_Terminal_Thickness"] / 2
    for i in range(6):
        py = yc + (i - 2.5) * v["UNVERIFIED_Drive_Encoder_Pin_Pitch"]
        pin = _body(util.cylinder(comp, (far - sx * sw, py, zc),
                                  (mouth_x + sx * sw, py, zc), pin_r,
                                  name=f"{corner}_Encoder_Contact_{i + 1}"))
        _finish(pin, BRASS, "Drive_Terminal_Brass", "PRELIMINARY six contacts; pin numbering requires connector-view check")
    return (mouth_x, yc, zc)


def _coupler(ctx, parent, corner, d, wheel):
    # Four independent child occurrences are essential: one occurrence with four
    # bodies and four rigid joints would mechanically lock all four wheels together.
    # The contracted Shaft_Couplers occurrence owns FL's physical part. The
    # remaining three occurrences articulate independently below it; do not
    # put all four adapter bodies in one rigid occurrence.
    occ = parent if corner == "FL" else ctx.add(parent, f"Coupler_{corner}")
    comp, v, sy = occ.component, ctx.v, d["sy"]
    x, _, z = d["wc"]
    start, end = d["cstart"], d["cend"]
    fit = v["UNVERIFIED_Drive_Fit_Clearance"]
    over = v["UNVERIFIED_Drive_Cut_Overrun"]
    hex_start = end - sy * v["UNVERIFIED_Drive_Coupler_Hex_Length"]
    coupler = _body(util.cylinder(comp, (x, start, z), (x, hex_start, z),
                                  v["UNVERIFIED_Drive_Coupler_Diameter"] / 2,
                                  name=f"{corner}_Black_Plastic_Wheel_Coupler"))
    sk = util.sketch(comp, "XZ", name=f"{corner}_Coupler_External_Hex")
    _hex(sk, x, z, v["UNVERIFIED_Drive_Coupler_Hex_AF"])
    _along_y(comp, sk, hex_start - sy * fit, end, op="join", participants=[coupler])
    sk = util.sketch(comp, "XZ", name=f"{corner}_Coupler_Blind_Double_D_Socket")
    _double_d(sk, x, z, v["UNVERIFIED_Shaft_Diameter"] / 2 + fit,
              v["UNVERIFIED_Drive_Shaft_Across_Flats"] + 2 * fit)
    _along_y(comp, sk, start - sy * over,
             start + sy * v["UNVERIFIED_Drive_Coupler_Socket_Depth"], op="cut", participants=[coupler])
    util.cylinder(comp, (x, start, z), (x, end + sy * over, z),
                  v["UNVERIFIED_Drive_Shaft_Axial_Bore"] / 2, op="cut", participants=[coupler])
    coupler.name = f"{corner}_Black_Plastic_Wheel_Coupler"
    _contact_phase(comp,[coupler],v,d["wc"],f"{corner}_Coupler_Contact_Pose")
    _finish(coupler, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED plastic collar + external hex + flat socket; axial screw omitted")
    util.rigid(occ, wheel, f"J_Coupler_{corner}_To_Wheel")
    radius = max(v["UNVERIFIED_Drive_Coupler_Diameter"] / 2,
                 v["UNVERIFIED_Drive_Coupler_Hex_AF"] / math.sqrt(3))
    ctx.keepout(f"SHAFT_{corner}", (x - radius, min(d["face"], end), z - radius),
                (x + radius, max(d["face"], end), z + radius))


def _barrel(comp, c, u, r, h, rc, bore, name):
    """Revolve an arc/line annulus about u; circle centre is the wheel centre.

    Meridian rho(t)=sqrt(R^2-t^2)-rc. For every revolved surface point,
    |point-wheel_center|^2 <= t^2+(rc+rho)^2=R^2. Consequently its distance
    from wheel axis Y is <=R, with equality at the top middle (t=0).
    """
    p0, p1 = _point(c, u, -h), _point(c, u, h)
    axis = util.axis_line(comp, p0, p1, name=f"{name}_Inclined_Axis")
    radial = util.axis_line(comp, c, (c[0], c[1], c[2] + r), name=f"{name}_Radial_Plane_Datum")
    pin = comp.constructionPlanes.createInput()
    pin.setByTwoEdges(axis, radial)  # Confirmed in the installed Fusion stubs.
    plane = comp.constructionPlanes.add(pin)
    plane.name = f"{name}_Meridian_Plane"
    plane.isLightBulbOn = False
    sk = util.sketch(comp, plane=plane, name=f"{name}_Arc_And_Bore_Profile")
    end_r = math.sqrt(r * r - h * h) - rc
    upper0, upper1 = (p0[0], p0[1], p0[2] + end_r), (p1[0], p1[1], p1[2] + end_r)
    lower0, lower1 = (p0[0], p0[1], p0[2] + bore), (p1[0], p1[1], p1[2] + bore)
    lines = sk.sketchCurves.sketchLines
    side0 = lines.addByTwoPoints(util.sk_pt(sk, *lower0), util.sk_pt(sk, *upper0))
    side1 = lines.addByTwoPoints(util.sk_pt(sk, *upper1), util.sk_pt(sk, *lower1))
    arc = sk.sketchCurves.sketchArcs.addByThreePoints(
        side0.endSketchPoint, util.sk_pt(sk, c[0], c[1], c[2] + r - rc), side1.startSketchPoint)
    lines.addByTwoPoints(side1.endSketchPoint, side0.startSketchPoint)
    # addDiameterDimension accepts arcs as well as circles (installed stubs).
    dim = sk.sketchDimensions.addDiameterDimension(
        arc, util.sk_pt(sk, c[0], c[1], c[2] + 1.5 * (r - rc)))
    dim.parameter.expression = "Wheel_Diameter"
    body = _body(util.revolve(comp, util.outer_profile(sk), axis, name=name))
    sk.isLightBulbOn = False
    axis.parentSketch.isLightBulbOn = False
    radial.parentSketch.isLightBulbOn = False
    return body


def _side_frames(comp, v, corner, wc, s):
    r, _, rc, a, hw, inner, seat = _wheel_numbers(v)
    count = int(v["UNVERIFIED_Roller_Count"])
    pitch = 2 * math.pi / count
    x, y, z = wc
    ri = v["UNVERIFIED_Drive_Rim_Inner_Radius"]
    root = v["UNVERIFIED_Drive_Rim_Base_Radius"]
    tip = r - v["UNVERIFIED_Drive_Rim_Tip_Clearance"]
    hub_r = v["UNVERIFIED_Drive_Hub_Radius"]
    spokes = int(v["UNVERIFIED_Drive_Hub_Spoke_Count"])
    for side in (-1, 1):
        # Lobe centre follows the actual axle/side-frame intersection, rather
        # than putting symmetric lobes under skew axles on both sides.
        phase = math.atan2(side * s * seat * math.tan(a), rc)
        pts = []
        for i in range(count):
            for offset, radius in ((-0.5, root), (-0.18, tip - (tip - root) * 0.06),
                                   (0, tip), (0.18, tip - (tip - root) * 0.06)):
                th = phase + (i + offset) * pitch
                pts.append((x + radius * math.sin(th), 0, z + radius * math.cos(th)))
        sk = util.sketch(comp, "XZ", name=f"{corner}_Red_Scalloped_Frame_{side}_Profile")
        util.polyline(sk, pts)
        util.circle(sk, (x, 0, z), ri)
        rim = _body(_along_y(comp, sk, y + side * inner, y + side * hw,
                             "UNVERIFIED_Drive_Rim_Thickness", name=f"{corner}_Red_Side_Frame_{side}"))
        _finish(rim, RED, "OhStem_Wheel_Red", "IMAGE_DERIVED scalloped red side frame; polygonal scallops approximate moulded radii")
        sk = util.sketch(comp, "XZ", name=f"{corner}_Black_Spoke_Insert_{side}_Profile")
        util.circle(sk, (x, 0, z), ri)
        util.circle(sk, (x, 0, z), hub_r)
        insert = _body(_along_y(comp, sk, y + side * (hw - v["UNVERIFIED_Drive_Hub_Insert_Thickness"]),
                                y + side * hw, "UNVERIFIED_Drive_Hub_Insert_Thickness",
                                name=f"{corner}_Black_Spoke_Insert_{side}"))
        # Six closed trapezoidal windows leave an outer ring and radial spokes.
        for i in range(spokes):
            th = i * 2 * math.pi / spokes
            half = 0.22 * 2 * math.pi / spokes
            rad0, rad1 = hub_r + (ri - hub_r) * 0.18, ri - (ri - hub_r) * 0.18
            sk = util.sketch(comp, "XZ", name=f"{corner}_Spoke_Window_{side}_{i + 1}")
            util.polyline(sk, [(x + radius * math.sin(angle), 0, z + radius * math.cos(angle))
                              for radius, angle in ((rad0, th - half), (rad1, th - half),
                                                    (rad1, th + half), (rad0, th + half))])
            over = v["UNVERIFIED_Drive_Cut_Overrun"]
            _along_y(comp, sk, y + side * (hw - v["UNVERIFIED_Drive_Hub_Insert_Thickness"] - over),
                     y + side * (hw + over), op="cut", participants=[insert])
        _finish(insert, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED black spoke face insert; window proportions UNVERIFIED")


def _wheel(ctx, parent, corner, d):
    occ = ctx.add(parent, f"Wheel_{corner}")
    comp, v, wc = occ.component, ctx.v, d["wc"]
    r, h, rc, a, hw, _, seat = _wheel_numbers(v)
    x, y, z = wc
    s = ROLLER_HANDEDNESS[corner]
    u = (s * math.sin(a), math.cos(a), 0)
    fit, over = v["UNVERIFIED_Drive_Fit_Clearance"], v["UNVERIFIED_Drive_Cut_Overrun"]
    sk = util.sketch(comp, "XZ", name=f"{corner}_Hub_Sleeve_And_Axial_Screw_Bore")
    util.circle(sk, (x, 0, z), v["UNVERIFIED_Drive_Hub_Radius"])
    util.circle(sk, (x, 0, z), v["UNVERIFIED_Drive_Hub_Screw_Diameter"] / 2)
    hub = _body(_along_y(comp, sk, y - hw, y + hw, "UNVERIFIED_Wheel_Width", name=f"{corner}_Black_Hub_Sleeve"))
    inner_y = params.wheel_inner_y(v, corner)
    sk = util.sketch(comp, "XZ", name=f"{corner}_Inboard_Hex_Coupler_Recess")
    _hex(sk, x, z, v["UNVERIFIED_Drive_Coupler_Hex_AF"] + 2 * fit)
    _along_y(comp, sk, inner_y - d["sy"] * over,
             inner_y + d["sy"] * (v["UNVERIFIED_Drive_Coupler_Engagement"] + fit),
             op="cut", participants=[hub])
    _finish(hub, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED black central hub; inner hex engagement and bore need measurement")
    wheel_axis = util.axis_line(comp, (x, y - hw, z), (x, y + hw, z), name=f"{corner}_Wheel_Axis_Y")
    _side_frames(comp, v, corner, wc, s)
    centre = (x, y, z + rc)
    axle_r = v["UNVERIFIED_Drive_Roller_Axle_Diameter"] / 2
    # Drill real oblique seats through both side frames before adding axles.
    # Pattern the cut feature, so every station has the same clearance bore.
    frames = [comp.bRepBodies.item(i) for i in range(comp.bRepBodies.count)
              if comp.bRepBodies.item(i).name.startswith(f"{corner}_Red_Side_Frame_")]
    drill_h = (hw + over) / math.cos(a)
    seat_cut = util.cylinder(comp, _point(centre, u, -drill_h),
                             _point(centre, u, drill_h), axle_r + fit,
                             op="cut", participants=frames)
    util.circular_pattern(comp, [seat_cut], wheel_axis, "UNVERIFIED_Roller_Count",
                          name=f"{corner}_Roller_Axle_Clearance_Seats")
    roller = _barrel(comp, centre, u, r, h, rc, axle_r + fit, f"{corner}_Roller_Seed")
    _finish(roller, BLACK, "OhStem_Motor_Black", "IMAGE_DERIVED black barrel; circular meridian is a conservative envelope approximation")
    axle_h = seat / math.cos(a)
    axle = _body(util.cylinder(comp, _point(centre, u, -axle_h), _point(centre, u, axle_h),
                               axle_r, name=f"{corner}_Axle_Seed"))
    _finish(axle, SILVER, "Drive_Motor_Metal", "PRELIMINARY inclined metal axle, nominal contact with frame seats")
    seeds = [roller, axle]
    for sign in (-1, 1):
        t0 = sign * (h + v["UNVERIFIED_Drive_Roller_End_Clearance"])
        t1 = t0 + sign * v["UNVERIFIED_Drive_Roller_Bush_Length"]
        bush = _body(util.cylinder(comp, _point(centre, u, t0), _point(centre, u, t1),
                                   v["UNVERIFIED_Drive_Roller_Bush_Diameter"] / 2,
                                   name=f"{corner}_Bush_Seed_{sign}"))
        util.cylinder(comp, _point(centre, u, t0 - sign * over), _point(centre, u, t1 + sign * over),
                      axle_r + fit, op="cut", participants=[bush])
        _finish(bush, WHITE, "Drive_Socket_White", "IMAGE_DERIVED light-coloured roller end bush; dimensions UNVERIFIED")
        seeds.append(bush)
    util.circular_pattern(comp, seeds, wheel_axis, "UNVERIFIED_Roller_Count", name=f"{corner}_Inclined_Roller_Stations")
    label = "s=+1; top axis=(+sin(a),cos(a),0); X diagonal (+1,+1,0)" if s > 0 else "s=-1; top axis=(-sin(a),cos(a),0); X diagonal (+1,-1,0)"
    counters = {"Roller": 0, "Axle": 0, "Bush": 0}
    for i in range(comp.bRepBodies.count):
        body = comp.bRepBodies.item(i)
        for kind in counters:
            if body.name.startswith(f"{corner}_{kind}_"):
                counters[kind] += 1
                body.name = f"{corner}_{kind}_{counters[kind]:02d}"
                rgb, appearance = {"Roller": (BLACK, "OhStem_Motor_Black"),
                                   "Axle": (SILVER, "Drive_Motor_Metal"),
                                   "Bush": (WHITE, "Drive_Socket_White")}[kind]
                _finish(body, rgb, appearance, "PRELIMINARY patterned roller assembly; dimensions require measurement")
                break
        util.tag(body, "roller_handedness", label)
    util.tag(occ, "roller_handedness", label)
    phase = _contact_phase(comp,[comp.bRepBodies.item(i) for i in range(comp.bRepBodies.count)],
                           v,wc,f"{corner}_Wheel_Ground_Contact_Pose")
    posed_u = (u[0]*math.cos(phase),u[1],-u[0]*math.sin(phase))
    util.tag(roller, "top_axis_world", ",".join(f"{q:.9f}" for q in posed_u))
    util.tag(occ,"contact_pose_deg",math.degrees(phase))
    util.tag(roller, "contact_diameter_expression", "Wheel_Diameter")
    wheel_axis.parentSketch.isLightBulbOn = False
    ctx.anchor(f"WHEEL_CENTER_{corner}", wc, (0, d["sy"], 0), "World Y axle; nominal radius = Wheel_Diameter/2")
    ctx.keepout(f"WHEEL_{corner}", (x - r - 3, y - hw - 3, z - r - 3),
                (x + r + 3, y + hw + 3, z + r + 3))
    util.revolute(occ, ctx.occ[f"Motor_{corner}"], wc, "Y", f"J_Wheel_{corner}_Rev")
    return occ


def build(ctx):
    layout = _layouts(ctx)
    motors = ctx.add(None, "02_Motor_Assemblies")
    wheels = ctx.add(None, "03_Mecanum_Wheels")
    for corner in params.CORNERS:
        _motor(ctx, ctx.add(motors, f"Motor_{corner}"), corner, layout[corner])
    mounts = ctx.add(motors, "Motor_Mounts")
    sk = util.sketch(mounts.component, "XZ", name="Direct_M3x25_To_Beam_X_Side_Flanges_NO_Separate_Brackets")
    for corner in params.CORNERS:
        for i in (1, 2):
            p = ctx.anchors[f"MOTOR_BOLT_AXIS_{corner}_{i}"]["p"]
            sp = sk.sketchPoints.add(util.sk_pt(sk, *p, flat=False))
            util.tag(sp, "anchor", f"MOTOR_BOLT_AXIS_{corner}_{i}")
    sk.isLightBulbOn = False
    util.tag(mounts.component, "mounting", "IMAGE_DERIVED direct horizontal through-body bolts to integral Beam X flanges; no separate brackets")
    couplers = ctx.add(motors, "Shaft_Couplers")
    for corner in params.CORNERS:
        wheel = _wheel(ctx, wheels, corner, layout[corner])
        _coupler(ctx, couplers, corner, layout[corner], wheel)
    ctx.note("Drive: blue FL/FR plain motors, black RL/RR Hall encoder motors; project M1/M2/E1/E2 wiring is not an official port map.")
    ctx.note("Drive uses MOTOR_BOLT_AXIS_* horizontal Y bores, not MOTOR_BOLT_* top projections. Provisional inboard nut pockets reconcile shared 22 mm body width with chassis 18 mm grip; confirm on hardware.")
    ctx.note("Drive: arc-revolved barrels patterned nine times (UNVERIFIED photo count). Odd roller counts use half-pitch contact phase, applied equally to wheel, coupler and keyed output shaft. FL/RR projected top axes have x*y>0, FR/RL x*y<0. Rollers/axles fixed within wheel occurrence; only four wheel revolute joints.")
    ctx.note("Drive: all motor, shaft, coupler, hub and roller detail dimensions UNVERIFIED; hidden Hall internals and tail connector direction are placeholders. Rebuild after parameter edits; confirm interference and joint motion in Fusion.")
