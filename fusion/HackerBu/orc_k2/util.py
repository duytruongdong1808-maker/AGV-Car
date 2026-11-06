"""Shared Fusion API helpers for the ORC K2 builder modules.

Conventions (see docs/CONTRACT.md):
  * Every public helper takes millimetres and world coordinates (x, y, z).
  * Fusion's internal unit is cm; conversion happens only here.
  * Every occurrence keeps an identity transform, so component space == world
    space and sketches can be fed world points directly.
  * A distance argument may be a float (mm) or a string Fusion expression that
    references User Parameters, e.g. "UNVERIFIED_Chassis_Thickness".
"""

import math

import adsk.core
import adsk.fusion

MARK_GROUP = "ORC_K2"
MARK_NAME = "design"

OPS = {
    "new": adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
    "join": adsk.fusion.FeatureOperations.JoinFeatureOperation,
    "cut": adsk.fusion.FeatureOperations.CutFeatureOperation,
    "intersect": adsk.fusion.FeatureOperations.IntersectFeatureOperation,
}


def app():
    return adsk.core.Application.get()


def cm(v_mm):
    return v_mm / 10.0


def P3(x, y, z):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def V3(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def vin(value):
    """ValueInput from a float in mm or a Fusion expression string."""
    if isinstance(value, str):
        return adsk.core.ValueInput.createByString(value)
    return adsk.core.ValueInput.createByReal(cm(value))


def collection(items):
    oc = adsk.core.ObjectCollection.create()
    for it in items:
        oc.add(it)
    return oc


# --------------------------------------------------------------------------
# Document targeting (never touch another open design)
# --------------------------------------------------------------------------

def _design_of(doc):
    prod = doc.products.itemByProductType("DesignProductType")
    return adsk.fusion.Design.cast(prod) if prod else None


def new_design(name):
    doc = app().documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(app().activeProduct)
    design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    design.attributes.add(MARK_GROUP, MARK_NAME, name)
    return design


def find_target_design(activate=True):
    """Return the marked ORC K2 design (activating its document) or None."""
    for doc in app().documents:
        design = _design_of(doc)
        if design and design.attributes.itemByName(MARK_GROUP, MARK_NAME):
            if activate and app().activeDocument != doc:
                doc.activate()
            return design
    return None


def target_design():
    design = adsk.fusion.Design.cast(app().activeProduct)
    if design is None or design.attributes.itemByName(MARK_GROUP, MARK_NAME) is None:
        raise RuntimeError("Active document is not the ORC_K2 design; refusing to modify it")
    return design


# --------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------

def ensure_params(design, plist, reset=False):
    """Create missing User Parameters; with reset=True overwrite existing ones."""
    up = design.userParameters
    for name, value, unit, status, comment in plist:
        expr = f"{value} {unit}" if unit else f"{value}"
        note = f"[{status}] {comment}"
        p = up.itemByName(name)
        if p is None:
            up.add(name, adsk.core.ValueInput.createByString(expr), unit, note)
        elif reset:
            p.expression = expr
            p.comment = note


def read_params(design):
    """name -> value in mm (length params) or raw value (unitless)."""
    out = {}
    for i in range(design.userParameters.count):
        p = design.userParameters.item(i)
        out[p.name] = p.value * 10.0 if p.unit in ("mm", "cm", "m", "in") else p.value
    return out


# --------------------------------------------------------------------------
# Components / occurrences
# --------------------------------------------------------------------------

def add_component(parent, name):
    """New component under `parent` (an Occurrence proxy, or None for root).

    Returns the occurrence as a proxy in the root assembly context, which is
    what joints, interference checks and exports need.
    """
    root = target_design().rootComponent
    ident = adsk.core.Matrix3D.create()
    if parent is None:
        occ = root.occurrences.addNewComponent(ident)
    else:
        occ = parent.component.occurrences.addNewComponent(ident).createForAssemblyContext(parent)
    occ.component.name = name
    return occ


def delete_top(name):
    root = target_design().rootComponent
    for i in range(root.occurrences.count - 1, -1, -1):
        occ = root.occurrences.item(i)
        if occ.component.name == name:
            occ.deleteMe()


# --------------------------------------------------------------------------
# Sketches
# --------------------------------------------------------------------------

def base_plane(comp, base):
    return {"XY": comp.xYConstructionPlane, "XZ": comp.xZConstructionPlane,
            "YZ": comp.yZConstructionPlane}[base]


def sketch(comp, base="XY", name=None, plane=None):
    sk = comp.sketches.add(plane if plane is not None else base_plane(comp, base))
    if name:
        sk.name = name
    return sk


def sk_pt(sk, x, y, z, flat=True):
    """World point -> sketch space (z dropped for planar sketch geometry)."""
    p = sk.modelToSketchSpace(P3(x, y, z))
    if flat:
        p.z = 0
    return p


def sketch_normal(sk):
    n = sk.xDirection.crossProduct(sk.yDirection)
    n.normalize()
    return n


def rect(sk, a, b):
    """Axis-aligned (in sketch space) rectangle from two world corners."""
    return sk.sketchCurves.sketchLines.addTwoPointRectangle(sk_pt(sk, *a), sk_pt(sk, *b))


def circle(sk, c, r):
    return sk.sketchCurves.sketchCircles.addByCenterRadius(sk_pt(sk, *c), cm(r))


def polyline(sk, pts, closed=True):
    lines = sk.sketchCurves.sketchLines
    sp = [sk_pt(sk, *p) for p in pts]
    out = []
    for i in range(1, len(sp)):
        start = out[-1].endSketchPoint if out else sp[0]
        out.append(lines.addByTwoPoints(start, sp[i]))
    if closed and out:
        out.append(lines.addByTwoPoints(out[-1].endSketchPoint, out[0].startSketchPoint))
    return out


def slot(sk, c0, c1, width):
    """Obround slot between two world centre points, as lines + arcs."""
    p0, p1 = sk_pt(sk, *c0), sk_pt(sk, *c1)
    dx, dy = p1.x - p0.x, p1.y - p0.y
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    nx, ny = -uy, ux
    r = cm(width) / 2.0
    P = adsk.core.Point3D.create
    a0, a1 = P(p0.x + nx * r, p0.y + ny * r, 0), P(p1.x + nx * r, p1.y + ny * r, 0)
    b0, b1 = P(p0.x - nx * r, p0.y - ny * r, 0), P(p1.x - nx * r, p1.y - ny * r, 0)
    lines, arcs = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchArcs
    l1 = lines.addByTwoPoints(a0, a1)
    l2 = lines.addByTwoPoints(b1, b0)
    arcs.addByThreePoints(l1.endSketchPoint, P(p1.x + ux * r, p1.y + uy * r, 0), l2.startSketchPoint)
    arcs.addByThreePoints(l2.endSketchPoint, P(p0.x - ux * r, p0.y - uy * r, 0), l1.startSketchPoint)


def profiles(sk):
    return [sk.profiles.item(i) for i in range(sk.profiles.count)]


def outer_profile(sk):
    """Profile with the largest bounding box (outline with its holes as inner loops)."""
    best, best_d = None, -1.0
    for pr in profiles(sk):
        bb = pr.boundingBox
        d = bb.minPoint.distanceTo(bb.maxPoint)
        if d > best_d:
            best, best_d = pr, d
    return best


def profile_at(sk, x, y, z):
    """Smallest-area profile whose bounding box contains the world point."""
    p = sk_pt(sk, x, y, z)
    best, best_a = None, None
    for pr in profiles(sk):
        bb = pr.boundingBox
        if bb.minPoint.x - 1e-6 <= p.x <= bb.maxPoint.x + 1e-6 and bb.minPoint.y - 1e-6 <= p.y <= bb.maxPoint.y + 1e-6:
            a = pr.areaProperties().area
            if best is None or a < best_a:
                best, best_a = pr, a
    return best


# --------------------------------------------------------------------------
# Features
# --------------------------------------------------------------------------

def _name_bodies(feat, name):
    if not name:
        return
    n = feat.bodies.count
    for i in range(n):
        feat.bodies.item(i).name = name if n == 1 else f"{name}_{i + 1}"


def extrude(comp, profs, distance, start=None, negative=False, op="new",
            participants=None, name=None, feature_name=None):
    """One-sided extrude of profile(s) along the sketch normal.

    distance: mm float (sign gives direction) or expression string.
    start: optional start offset from the sketch plane (mm or expression).
    participants: bodies for join/cut/intersect.
    """
    if not isinstance(profs, (list, tuple)):
        profs = [profs]
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(collection(profs) if len(profs) > 1 else profs[0], OPS[op])
    if not isinstance(distance, str) and distance < 0:
        negative, distance = not negative, -distance
    direction = (adsk.fusion.ExtentDirections.NegativeExtentDirection if negative
                 else adsk.fusion.ExtentDirections.PositiveExtentDirection)
    inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(vin(distance)), direction)
    if start is not None and (isinstance(start, str) or abs(start) > 1e-9):
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(vin(start))
    if participants:
        inp.participantBodies = list(participants)
    feat = ext.add(inp)
    if feature_name:
        feat.name = feature_name
    _name_bodies(feat, name)
    return feat


def extrude_symmetric(comp, profs, total, op="new", participants=None, name=None):
    if not isinstance(profs, (list, tuple)):
        profs = [profs]
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(collection(profs) if len(profs) > 1 else profs[0], OPS[op])
    inp.setSymmetricExtent(vin(total), True)
    if participants:
        inp.participantBodies = list(participants)
    feat = ext.add(inp)
    _name_bodies(feat, name)
    return feat


_AXIS_PLANE = {0: "YZ", 1: "XZ", 2: "XY"}


def _axis_index(p0, p1):
    d = [p1[i] - p0[i] for i in range(3)]
    nz = [i for i in range(3) if abs(d[i]) > 1e-9]
    return nz[0] if len(nz) == 1 else None


def _extrude_along_axis(comp, sk, prof, p0, p1, op, participants, name):
    """Extrude a profile sketched on a base plane from world p0 to p1 (axis-aligned)."""
    n = sketch_normal(sk)
    nv = (n.x, n.y, n.z)
    s0 = sum(p0[i] * nv[i] for i in range(3))
    s1 = sum(p1[i] * nv[i] for i in range(3))
    return extrude(comp, prof, s1 - s0, start=s0, op=op, participants=participants, name=name)


def box(comp, a, b, name=None, op="new", participants=None):
    """Axis-aligned box between world corners a and b."""
    x0, x1 = sorted((a[0], b[0]))
    y0, y1 = sorted((a[1], b[1]))
    z0, z1 = sorted((a[2], b[2]))
    sk = sketch(comp, "XY", name=f"{name or 'box'}_sk")
    rect(sk, (x0, y0, 0), (x1, y1, 0))
    return extrude(comp, sk.profiles.item(0), z1 - z0, start=z0, op=op,
                   participants=participants, name=name)


def cylinder(comp, p0, p1, r, name=None, op="new", participants=None):
    """Solid cylinder of radius r (mm) from world point p0 to p1 (any direction)."""
    ax = _axis_index(p0, p1)
    if ax is not None:
        sk = sketch(comp, _AXIS_PLANE[ax], name=f"{name or 'cyl'}_sk")
        circle(sk, p0, r)
        return _extrude_along_axis(comp, sk, sk.profiles.item(0), p0, p1, op, participants, name)
    # general direction: plane normal to a sketch line, through its midpoint
    path_sk = sketch(comp, "XY", name=f"{name or 'cyl'}_axis")
    line = path_sk.sketchCurves.sketchLines.addByTwoPoints(
        sk_pt(path_sk, *p0, flat=False), sk_pt(path_sk, *p1, flat=False))
    line.isConstruction = True
    pin = comp.constructionPlanes.createInput()
    pin.setByDistanceOnPath(line, adsk.core.ValueInput.createByReal(0.5))
    pl = comp.constructionPlanes.add(pin)
    pl.isLightBulbOn = False
    sk = sketch(comp, plane=pl, name=f"{name or 'cyl'}_sk")
    mid = [(p0[i] + p1[i]) / 2.0 for i in range(3)]
    circle(sk, mid, r)
    length = math.dist(p0, p1)
    return extrude_symmetric(comp, sk.profiles.item(0), length, op=op, participants=participants, name=name)


def axis_line(comp, p0, p1, name=None):
    """Construction sketch line (usable as pattern / revolve axis)."""
    sk = sketch(comp, "XY", name=name or "axis")
    ln = sk.sketchCurves.sketchLines.addByTwoPoints(sk_pt(sk, *p0, flat=False), sk_pt(sk, *p1, flat=False))
    ln.isConstruction = True
    return ln


def revolve(comp, prof, axis, angle_deg=360.0, op="new", participants=None, name=None):
    rev = comp.features.revolveFeatures
    inp = rev.createInput(prof, axis, OPS[op])
    inp.setAngleExtent(False, adsk.core.ValueInput.createByString(f"{angle_deg} deg"))
    if participants:
        inp.participantBodies = list(participants)
    feat = rev.add(inp)
    _name_bodies(feat, name)
    return feat


def circular_pattern(comp, entities, axis, count, name=None):
    """Pattern bodies or features around an axis. count: int or expression."""
    cp = comp.features.circularPatternFeatures
    inp = cp.createInput(collection(entities), axis)
    inp.quantity = (adsk.core.ValueInput.createByString(count) if isinstance(count, str)
                    else adsk.core.ValueInput.createByReal(count))
    inp.totalAngle = adsk.core.ValueInput.createByString("360 deg")
    inp.isSymmetric = False
    feat = cp.add(inp)
    if name:
        feat.name = name
    return feat


def sweep_circle(comp, waypoints, diameter, name=None):
    """Round cable: fitted 3D spline through world waypoints, swept circle."""
    sk = sketch(comp, "XY", name=f"{name or 'cable'}_path")
    pts = collection([sk_pt(sk, *p, flat=False) for p in waypoints])
    spline = sk.sketchCurves.sketchFittedSplines.add(pts)
    path = comp.features.createPath(spline, False)
    pin = comp.constructionPlanes.createInput()
    pin.setByDistanceOnPath(spline, adsk.core.ValueInput.createByReal(0.0))
    pl = comp.constructionPlanes.add(pin)
    pl.isLightBulbOn = False
    psk = sketch(comp, plane=pl, name=f"{name or 'cable'}_section")
    circle(psk, waypoints[0], diameter / 2.0)
    sw = comp.features.sweepFeatures
    inp = sw.createInput(psk.profiles.item(0), path, OPS["new"])
    feat = sw.add(inp)
    _name_bodies(feat, name)
    return feat


# --------------------------------------------------------------------------
# Joints (as-built: everything is modelled in place)
# --------------------------------------------------------------------------

def joint_point(occ, x, y, z, name="JointRef"):
    """Sketch point in occ's component at a world location, as a root-context proxy."""
    comp = occ.component
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = name
    sp = sk.sketchPoints.add(sk_pt(sk, x, y, z, flat=False))
    return sp.createForAssemblyContext(occ)


def rigid(occ_a, occ_b, name):
    root = target_design().rootComponent
    ji = root.asBuiltJoints.createInput(occ_a, occ_b, None)
    ji.setAsRigidJointMotion()
    j = root.asBuiltJoints.add(ji)
    j.name = name
    return j


_JDIR = {
    "X": adsk.fusion.JointDirections.XAxisJointDirection,
    "Y": adsk.fusion.JointDirections.YAxisJointDirection,
    "Z": adsk.fusion.JointDirections.ZAxisJointDirection,
}


def revolute(occ_moving, occ_fixed, origin, axis, name):
    """As-built revolute joint about a world axis ('X'|'Y'|'Z') through origin (mm)."""
    root = target_design().rootComponent
    geo = adsk.fusion.JointGeometry.createByPoint(joint_point(occ_moving, *origin, name=f"{name}_origin"))
    ji = root.asBuiltJoints.createInput(occ_moving, occ_fixed, geo)
    ji.setAsRevoluteJointMotion(_JDIR[axis])
    j = root.asBuiltJoints.add(ji)
    j.name = name
    return j


def joint_origin(occ, origin, name):
    """Named Joint Origin (world-aligned axes) - used for ROS reference frames."""
    comp = occ.component
    geo = adsk.fusion.JointGeometry.createByPoint(joint_point(occ, *origin, name=f"{name}_pt").nativeObject)
    jo = comp.jointOrigins.add(comp.jointOrigins.createInput(geo))
    jo.name = name
    return jo


# --------------------------------------------------------------------------
# Appearance (cosmetic, best effort)
# --------------------------------------------------------------------------

_APPEARANCE_CACHE = {}


def color(entity, rgb, name):
    """Assign a solid colour appearance (copied from a library plastic)."""
    design = target_design()
    ap = design.appearances.itemByName(name)
    if ap is None:
        base = _APPEARANCE_CACHE.get("base")
        if base is None:
            for lib in app().materialLibraries:
                if "Appearance" not in lib.name:
                    continue
                for cand in ("Plastic - Matte (Yellow)", "Plastic - Glossy (White)", "Paint - Enamel Glossy (White)"):
                    base = lib.appearances.itemByName(cand)
                    if base:
                        break
                if base:
                    break
            _APPEARANCE_CACHE["base"] = base
        if base is None:
            return None
        ap = design.appearances.addByCopy(base, name)
        for i in range(ap.appearanceProperties.count):
            prop = adsk.core.ColorProperty.cast(ap.appearanceProperties.item(i))
            if prop:
                prop.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
                break
    entity.appearance = ap
    return ap


def tag(entity, key, value):
    """Store verification metadata on a body/occurrence/component."""
    entity.attributes.add(MARK_GROUP, key, str(value))


# --------------------------------------------------------------------------
# Build context
# --------------------------------------------------------------------------

class Ctx:
    """Shared state passed to every module's build(ctx)."""

    def __init__(self, design):
        self.design = design
        self.root = design.rootComponent
        self.v = read_params(design)
        self.occ = {}       # component name -> root-context occurrence proxy
        self.anchors = {}   # name -> {"p": (x,y,z) mm, "dir": (dx,dy,dz), "note": str}
        self.keepouts = {}  # name -> ((xmin,ymin,zmin),(xmax,ymax,zmax)) mm
        self.notes = []     # human-readable build notes / warnings

    def add(self, parent, name):
        occ = add_component(parent, name)
        self.occ[name] = occ
        return occ

    def anchor(self, name, p, d=(0, 0, 0), note=""):
        self.anchors[name] = {"p": tuple(p), "dir": tuple(d), "note": note}

    def keepout(self, name, a, b):
        self.keepouts[name] = (tuple(min(a[i], b[i]) for i in range(3)),
                               tuple(max(a[i], b[i]) for i in range(3)))

    def note(self, msg):
        self.notes.append(msg)
