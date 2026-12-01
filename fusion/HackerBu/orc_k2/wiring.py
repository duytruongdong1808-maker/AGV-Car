"""Preliminary five-cable harness, planned from published cross-module anchors.

Only endpoint escape corridors may intersect their own connector envelopes.
Adjustable guide lanes, straight runs and tangent circular elbows are checked
against radius-inflated keepouts, connector corridors and earlier cables.
The final Fusion solid interference check remains required.
"""

import heapq
import math
import re

import adsk.core

from . import params, util


PARAMS = [
    ("UNVERIFIED_Wiring_Motor_Diameter", 2.0, "mm", "UNVERIFIED", "Measure overall two-wire motor lead envelope."),
    ("UNVERIFIED_Wiring_Encoder_Diameter", 3.5, "mm", "UNVERIFIED", "Measure six-wire PH harness overall envelope."),
    ("UNVERIFIED_Wiring_Battery_Diameter", 3.0, "mm", "UNVERIFIED", "Measure battery two-wire lead overall envelope."),
    ("UNVERIFIED_Wiring_Plug_Straight", 8.0, "mm", "UNVERIFIED", "Measure required straight plug/strain relief length; minimum 8 mm."),
    ("UNVERIFIED_Wiring_Clearance", 4.0, "mm", "UNVERIFIED", "Measure available harness routing clearance; extra allowance for spline bow."),
    ("UNVERIFIED_Wiring_Service_Slack", 5.0, "mm", "UNVERIFIED", "Extra polyline length in service bow; measure installed slack requirement."),
    ("UNVERIFIED_Wiring_Bend_Radius", 4.0, "mm", "UNVERIFIED", "Target cable centreline bend radius; confirm harness minimum bend radius."),
    ("UNVERIFIED_Wiring_Cable_Gap", 0.5, "mm", "UNVERIFIED", "Minimum additional space between routed cable envelopes; measure installation."),
    ("UNVERIFIED_Wiring_Deck_Clearance", 5.0, "mm", "UNVERIFIED", "Centreline height of low run above plate; measure under-hub room."),
    ("UNVERIFIED_Wiring_Upper_Separation", 5.0, "mm", "UNVERIFIED", "Vertical spacing of distinct upper cable lanes; measure service space."),
    ("UNVERIFIED_Wiring_Edge_Offset", 12.0, "mm", "UNVERIFIED", "Plain cable drop lane beyond plate Y edge; encoder lane uses twice this offset."),
    ("UNVERIFIED_Wiring_Plain_Lane_X", 14.0, "mm", "UNVERIFIED", "Front-motor cable return lane X; measure waist clearance."),
    ("UNVERIFIED_Wiring_Battery_Low_Z", 20.0, "mm", "UNVERIFIED", "Battery cable crossing height below flange and motors; measure ground clearance."),
    ("UNVERIFIED_Wiring_Max_Z_Above_Hub", 8.0, "mm", "UNVERIFIED", "User routing ceiling above hub top; must not exceed 8 mm."),
    ("UNVERIFIED_Wiring_Plate_Clearance", 1.0, "mm", "UNVERIFIED", "Minimum cable surface clearance from actual Beam X metal, including openings; at least 1 mm."),
    ("UNVERIFIED_Wiring_Exit_Lane_Y", 42.0, "mm", "UNVERIFIED", "Near-edge downward cable lane beside hub; measure available space."),
    ("UNVERIFIED_Wiring_Encoder_Left_Lane_Y", 50.0, "mm", "UNVERIFIED", "Separate low left-encoder lane beside hub; measure available space."),
]


def _require(ctx):
    anchors = ["HUB_PORT_DC5521", "BATTERY_HUB_PLUG_LEAD", "BATTERY_LEAD_EXIT", "PLATE_TOP_CENTER"]
    for corner, row in params.CORNERS.items():
        anchors.extend([f"HUB_PORT_{row[3]}",
                        f"ENCODER_CONN_{corner}" if row[2] else f"MOTOR_TERM_{corner}"])
    anchors.extend(f"HUB_PORT_GROVE_{i}" for i in range(1, 9))
    boxes = ["HUB_BODY", "USBC_ACCESS", "PWR_ACCESS", "GROVE_ACCESS", "BATTERY"]
    boxes.extend(f"{kind}_{c}" for kind in ("WHEEL", "MOTOR", "SHAFT") for c in params.CORNERS)
    for name in anchors:
        if name not in ctx.anchors:
            raise RuntimeError(f"wiring: missing required anchor {name}")
    for name in boxes:
        if name not in ctx.keepouts:
            raise RuntimeError(f"wiring: missing required keepout {name}")


def _add(p, d, distance):
    return tuple(p[i] + distance * d[i] for i in range(3))


def _unit(anchor, name):
    d = anchor["dir"]
    length = math.sqrt(sum(x * x for x in d))
    if length < 1e-9:
        raise RuntimeError(f"wiring: anchor {name} has zero connector direction")
    return tuple(x / length for x in d)


def _inflate(box, margin):
    return (tuple(x - margin for x in box[0]), tuple(x + margin for x in box[1]))


def _inside(p, box):
    return all(box[0][i] <= p[i] <= box[1][i] for i in range(3))


def _intersects(a, b, box):
    """Exact segment/AABB slab test, also catches boxes thinner than sample spacing."""
    lo, hi = 0.0, 1.0
    for i in range(3):
        d = b[i] - a[i]
        if abs(d) < 1e-10:
            if a[i] < box[0][i] or a[i] > box[1][i]:
                return False
        else:
            t0, t1 = sorted(((box[0][i] - a[i]) / d, (box[1][i] - a[i]) / d))
            lo, hi = max(lo, t0), min(hi, t1)
            if lo > hi:
                return False
    return True


def _segment_hits(a, b, key, box, corridors):
    corridor = (corridors or {}).get(key)
    if corridor and _inside(a,corridor) and _inside(b,corridor):
        return False
    return _intersects(a,b,box)


def _check(name, points, boxes, start_allowed=(), end_allowed=(), corridors=None):
    """Dense <= 1 mm sampling plus exact segment check; exceptions only at ends."""
    for j, (a, b) in enumerate(zip(points, points[1:])):
        allowed = set(start_allowed if j == 0 else ())
        if j == len(points) - 2:
            allowed.update(end_allowed)
        n = max(1, math.ceil(math.dist(a, b)))
        for keepout, box in boxes.items():
            if keepout in allowed:
                continue
            corridor = (corridors or {}).get(keepout)
            if corridor and _inside(a,corridor) and _inside(b,corridor):
                continue
            for k in range(n + 1):
                p = tuple(a[i] + (b[i] - a[i]) * k / n for i in range(3))
                if _inside(p, box):
                    raise RuntimeError(f"wiring: {name} violates keepout {keepout} at {p}")
            if _intersects(a, b, box):
                raise RuntimeError(f"wiring: {name} crosses keepout {keepout} on segment {j}")


def _escape(anchor, anchor_name, boxes, allowed, straight, clearance):
    """Leave the mouth along its outward insertion axis, clearing own envelopes."""
    p, d = tuple(anchor["p"]), _unit(anchor, anchor_name)
    distance = straight
    for key in allowed:
        box = boxes[key]
        # Ray/box exit; also handles a recessed mouth inside its case envelope.
        lo, hi = 0.0, float("inf")
        for i in range(3):
            if abs(d[i]) < 1e-10:
                if p[i] < box[0][i] or p[i] > box[1][i]:
                    hi = -1.0
                    break
            else:
                t0, t1 = sorted(((box[0][i] - p[i]) / d[i], (box[1][i] - p[i]) / d[i]))
                lo, hi = max(lo, t0), min(hi, t1)
        if hi >= lo:
            distance = max(distance, hi + clearance)
    return _add(p, d, distance)


def _route(name, a, b, boxes, plate_z, clearance):
    """Deterministic A* on a sparse orthogonal grid at inflated box boundaries.

    The plate is also blocked: this intentionally avoids claiming a cable hole
    without a measured chassis aperture. Lower routes close to the web are cheaper.
    """
    for key, box in boxes.items():
        if _inside(a, box) or _inside(b, box):
            raise RuntimeError(f"wiring: {name} connector escape remains inside {key}")
    coords = []
    for axis in range(3):
        values = {a[axis], b[axis]}
        for box in boxes.values():
            # Snap outward to coalesce nearly coincident obstacle boundaries.
            # Endpoints remain exact; this only adds free-route clearance.
            step = clearance/2
            values.update((math.floor((box[0][axis]-clearance)/step)*step,
                           math.ceil((box[1][axis]+clearance)/step)*step))
        if axis == 2:
            values.add(plate_z)
            values = {x for x in values if x >= clearance}
            values.update((a[axis], b[axis]))
        coords.append(sorted(values))
    start = tuple(coords[i].index(a[i]) for i in range(3))
    goal = tuple(coords[i].index(b[i]) for i in range(3))

    def point(node):
        return tuple(coords[i][node[i]] for i in range(3))

    def heuristic(p):
        return sum(abs(p[i] - b[i]) for i in range(3))

    queue = [(heuristic(a), 0.0, start)]
    cost, previous = {start: 0.0}, {}
    while queue:
        _, spent, node = heapq.heappop(queue)
        if spent != cost[node]:
            continue
        if node == goal:
            path = [point(node)]
            while node != start:
                node = previous[node]
                path.append(point(node))
            path.reverse()
            # Collapse collinear grid points to keep the spline editable.
            out = [path[0]]
            for j in range(1, len(path) - 1):
                u = tuple(path[j][i] - out[-1][i] for i in range(3))
                w = tuple(path[j + 1][i] - path[j][i] for i in range(3))
                if any(abs(u[i] * w[k] - u[k] * w[i]) > 1e-8
                       for i in range(3) for k in range(i)):
                    out.append(path[j])
            out.append(path[-1])
            return out
        p = point(node)
        for axis in range(3):
            for step in (-1, 1):
                index = node[axis] + step
                if not 0 <= index < len(coords[axis]):
                    continue
                nxt = list(node)
                nxt[axis] = index
                nxt = tuple(nxt)
                q = point(nxt)
                if any(_intersects(p, q, box) for box in boxes.values()):
                    continue
                length = math.dist(p, q)
                # Soft preference for routing along/under the plate, avoiding tall arches.
                weight = 1.0 + max(0.0, (p[2] + q[2]) / 2.0 - plate_z) / 50.0
                candidate = spent + length * weight
                if candidate < cost.get(nxt, float("inf")):
                    cost[nxt], previous[nxt] = candidate, node
                    heapq.heappush(queue, (candidate + heuristic(q), candidate, nxt))
    raise RuntimeError(f"wiring: {name}: no route around registered keepouts")


def _slack(points, boxes, extra):
    """Add a smooth open service bow with approximately `extra` mm extra length."""
    if extra <= 0:
        return points, False
    segments = sorted(range(len(points) - 1),
                      key=lambda j: (abs(points[j+1][2]-points[j][2]) < math.dist(points[j],points[j+1])*.99,
                                     -math.dist(points[j], points[j + 1]), j))
    for j in segments:
        a, b = points[j:j + 2]
        length = math.dist(a, b)
        if length < 4 * extra:
            continue
        tangent = tuple((b[i] - a[i]) / length for i in range(3))
        for axis in (2, 1, 0):
            normal = tuple((1.0 if i == axis else 0.0) - tangent[axis] * tangent[i]
                           for i in range(3))
            norm = math.sqrt(sum(x * x for x in normal))
            if norm < 1e-8:
                continue
            for sign in (1, -1):
                normal_unit = tuple(sign * x / norm for x in normal)

                def bow(height):
                    return [tuple(a[i] + (b[i] - a[i]) * k / 8.0
                                  + normal_unit[i] * height * math.sin(math.pi * k / 8.0) ** 2
                                  for i in range(3)) for k in range(9)]

                low, high = 0.0, length
                for _ in range(32):
                    middle = (low + high) / 2.0
                    arc = bow(middle)
                    added = sum(math.dist(p, q) for p, q in zip(arc, arc[1:])) - length
                    if added < extra:
                        low = middle
                    else:
                        high = middle
                arc = bow((low + high) / 2.0)
                if min(p[2] for p in arc) < 0:
                    continue
                if any(_intersects(p, q, box) for p, q in zip(arc, arc[1:])
                       for box in boxes.values()):
                    continue
                return points[:j] + arc + points[j + 2:], True
    return points, False


def _shortcut(points, boxes):
    out = [points[0]]
    index = 0
    while index < len(points) - 1:
        far = len(points) - 1
        while any(_intersects(points[index], points[far], box) for box in boxes.values()):
            far -= 1
            if far <= index:
                raise RuntimeError("wiring: no clear shortcut to next route point")
        out.append(points[far])
        index = far
    return out


def _extend_escape(anchor,key,p,boxes,clearance):
    for _ in range(len(boxes)+1):
        enclosing = [k for k,box in boxes.items() if _inside(p,box)]
        if not enclosing:
            return p
        p = _escape(anchor,key,boxes,enclosing,math.dist(anchor["p"],p),clearance)
    raise RuntimeError(f"wiring: {key} cannot leave expanded connector corridor")


def _rounded_route(points, boxes, radius, diameter, corridors=None):
    """Tangent circular elbows stay bounded; never fit an unconstrained spline."""
    clean = [points[0]]
    for p,q in zip(points[1:-1],points[2:]):
        u = tuple(p[i]-clean[-1][i] for i in range(3))
        v = tuple(q[i]-p[i] for i in range(3))
        if math.dist(clean[-1],p) < 1e-7:
            continue
        cross = (u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
        if sum(c*c for c in cross)<1e-12 and sum(u[i]*v[i] for i in range(3))>=0:
            continue
        clean.append(p)
    points = clean + [points[-1]]
    curves, samples, bounds = [], [points[0]], []
    def record(pts):
        bounds.append((tuple(min(p[i] for p in pts) for i in range(3)),
                       tuple(max(p[i] for p in pts) for i in range(3))))
    previous = points[0]
    for j in range(1, len(points)-1):
        p, before, after = points[j], points[j-1], points[j+1]
        la, lb = math.dist(before,p), math.dist(p,after)
        u = tuple((p[i]-before[i])/la for i in range(3))
        v = tuple((after[i]-p[i])/lb for i in range(3))
        dot = max(-1.0,min(1.0,sum(u[i]*v[i] for i in range(3))))
        if dot > 1-1e-8:
            continue
        if dot < -1+1e-8:
            raise RuntimeError("wiring: reversing route segment")
        angle = math.acos(dot)
        tangent = math.tan(angle/2)
        trim = min(radius*tangent,la*.45,lb*.45)
        normal = tuple((v[i]-dot*u[i])/math.sin(angle) for i in range(3))
        while True:
            r = trim/tangent
            if r <= diameter/2+.05:
                raise RuntimeError(f"wiring: bend radius {r:.3f} too small for diameter {diameter} at {p}; neighbours {before}, {after}")
            a = tuple(p[i]-u[i]*trim for i in range(3))
            c = tuple(a[i]+normal[i]*r for i in range(3))
            arc = [tuple(c[i]+(a[i]-c[i])*math.cos(angle*k/16)
                         +u[i]*r*math.sin(angle*k/16) for i in range(3))
                   for k in range(17)]
            if not any(_segment_hits(a,b,key,box,corridors)
                       for a,b in zip(arc,arc[1:]) for key,box in boxes.items()):
                break
            trim *= .75
        if math.dist(previous,arc[0]) > 1e-7:
            curves.append(("line",previous,arc[0]))
            record([previous,arc[0]])
            samples.append(arc[0])
        curves.append(("arc",arc[0],arc[8],arc[-1]))
        record(arc)
        samples.extend(arc[1:])
        previous = arc[-1]
    curves.append(("line",previous,points[-1]))
    record([previous,points[-1]])
    samples.append(points[-1])
    return curves, samples, bounds


def _sweep_route(comp, curves, diameter, name):
    sk = util.sketch(comp,"XY",name=name+"_Tangent_Route")
    entities = []
    for curve in curves:
        pts = [util.sk_pt(sk,*p,flat=False) for p in curve[1:]]
        if curve[0] == "line":
            entities.append(sk.sketchCurves.sketchLines.addByTwoPoints(*pts))
        else:
            entities.append(sk.sketchCurves.sketchArcs.addByThreePoints(*pts))
    path = comp.features.createPath(util.collection(entities),False)
    pin = comp.constructionPlanes.createInput()
    pin.setByDistanceOnPath(entities[0],adsk.core.ValueInput.createByReal(0))
    plane = comp.constructionPlanes.add(pin)
    plane.isLightBulbOn = False
    section = util.sketch(comp,plane=plane,name=name+"_Section")
    util.circle(section,curves[0][1],diameter/2)
    sweeps = comp.features.sweepFeatures
    feature = sweeps.add(sweeps.createInput(section.profiles.item(0),path,util.OPS["new"]))
    feature.bodies.item(0).name = name
    sk.isLightBulbOn = section.isLightBulbOn = False
    return feature


def _plug_corridor(ctx, start_name, diameter):
    start = ctx.anchors[start_name]
    if start["dir"][2] < .99:
        return {}
    x,y,z = start["p"]
    # A local plug fan-out must cross the connector strip to reach the edge.
    # It stays in one YZ plane, outside the raised lid, and cannot cross the lid.
    # No other keepout receives an exception.
    hub = ctx.keepouts["HUB_BODY"]
    tol = .001
    return {"HUB_BODY": ((x-tol,y-tol,z-diameter/2-tol),
                         (x+tol,hub[1][1]+diameter/2+1,
                          hub[1][2]+ctx.v["UNVERIFIED_Wiring_Max_Z_Above_Hub"]))}


def _dense(points, spacing=.25):
    out = [points[0]]
    for a,b in zip(points,points[1:]):
        n = max(1,math.ceil(math.dist(a,b)/spacing))
        out.extend(tuple(a[i]+(b[i]-a[i])*k/n for i in range(3)) for k in range(1,n+1))
    return out


def _check_hub_roof(ctx, name, points, diameter, corridor):
    hub = ctx.keepouts["HUB_BODY"]
    ceiling = hub[1][2]+ctx.v["UNVERIFIED_Wiring_Max_Z_Above_Hub"]
    for p in _dense(points):
        assert p[2]+diameter/2 <= ceiling+1e-6, f"{name}: above cable ceiling"
        over_case = (hub[0][0]-diameter/2 <= p[0] <= hub[1][0]+diameter/2 and
                     hub[0][1]-diameter/2 <= p[1] <= hub[1][1]+diameter/2)
        if over_case and p[2]+diameter/2 > hub[1][2]:
            assert corridor and _inside(p,corridor), f"{name}: cable over hub roof outside local plug exit"


def _check_plate(ctx, name, points, diameter):
    """Certify real metal clearance, allowing actual waist cut-outs/holes.

    Point-to-solid distance is 1-Lipschitz. Samples <=.25 mm apart, plus
    .025 mm allowance for the rounded-arc sampling sagitta, give a .15 mm
    conservative lower bound. This replaces the old false solid-web AABB;
    all registered keepouts are still checked separately.
    """
    plate_occ = ctx.occ["Beam_X_Main_Plate"]
    plates = [body.createForAssemblyContext(plate_occ) for body in plate_occ.component.bRepBodies]
    bb = plates[0].boundingBox
    bottom, top = bb.minPoint.z*10,bb.maxPoint.z*10
    margin = diameter/2+ctx.v["UNVERIFIED_Wiring_Plate_Clearance"]+.15
    lower_bound = float("inf")
    for p in _dense(points):
        z_distance = max(bottom-p[2],p[2]-top,0)
        if z_distance >= margin:
            distance = z_distance
        else:
            distance = min(util.app().measureManager.measureMinimumDistance(util.P3(*p),body).value*10
                           for body in plates)
        clearance = distance-diameter/2-.15
        assert clearance >= ctx.v["UNVERIFIED_Wiring_Plate_Clearance"]-1e-6, f"{name}: plate clearance {clearance:.3f} mm at {p}"
        lower_bound = min(lower_bound,clearance)
    ctx.note(f"{name}: actual Beam X solid clearance certified >= {lower_bound:.3f} mm, including sampling allowance; waist drop is outside the metal outline.")


def _plan(ctx, name, start_name, end_name, diameter, start_allowed, end_allowed, obstacles=None):
    v = ctx.v
    clearance = v["UNVERIFIED_Wiring_Clearance"]
    boxes = {key:_inflate(box,diameter/2) for key,box in ctx.keepouts.items()}
    boxes.update({key:_inflate(box,diameter/2) for key,box in (obstacles or {}).items()})
    start,end = ctx.anchors[start_name],ctx.anchors[end_name]
    straight = v["UNVERIFIED_Wiring_Plug_Straight"]
    b = _escape(end,end_name,boxes,end_allowed,straight,clearance)
    x = v["UNVERIFIED_Wiring_Plain_Lane_X"]
    y = v["UNVERIFIED_Wiring_Exit_Lane_Y"]
    deck = params.plate_top_z(v)+v["UNVERIFIED_Wiring_Deck_Clearance"]
    ex,ey,ez = end["p"]
    corridor = _plug_corridor(ctx,start_name,diameter)
    if start["dir"][2] > .99:
        assert straight <= 10, "top connector bend apex must be within 10 mm"
        sx,sy,sz = start["p"]
        h = sz+straight
        a = (sx,sy,h)
        if end_name == "MOTOR_TERM_FL":
            middle = [a,(sx,y,h),(sx,y,deck),(x,y,deck),(x,ey,deck),(x,ey,ez),b]
        elif end_name == "MOTOR_TERM_FR":
            middle = [a,(sx,y,h),(sx,y,deck),(sx,-y,deck),(x,-y,deck),
                      (x,ey,deck),(x,ey,ez),b]
        elif end_name == "ENCODER_CONN_RL":
            ly = v["UNVERIFIED_Wiring_Encoder_Left_Lane_Y"]
            middle = [a,(sx,ly,h),(sx,ly,deck),(-clearance,ly,deck),
                      (-clearance,ey,deck),(-clearance,ey,ez),b]
        else:
            ly = v["UNVERIFIED_Wiring_Encoder_Left_Lane_Y"]
            middle = [a,(sx,y,h),(sx,y,deck),(sx,-ly,deck),(-clearance,-ly,deck),
                      (-clearance,ey,deck),(-clearance,ey,ez),b]
    else:
        a = _escape(start,start_name,boxes,start_allowed,straight,clearance)
        low = v["UNVERIFIED_Wiring_Battery_Low_Z"]
        pack_x = ctx.keepouts["BATTERY"][1][0]+clearance+diameter/2
        far_x = b[0]+2*clearance
        turn_y = ctx.keepouts["BATTERY"][0][1]-5*clearance
        middle = [a,(a[0],a[1],low),(pack_x,a[1],low),(pack_x,turn_y,low),
                  (far_x,turn_y,low),(far_x,ey,low),(far_x,ey,ez),b]
    points = [tuple(start["p"])]+middle+[tuple(end["p"])]
    _check(name,points,boxes,start_allowed,end_allowed,corridor)
    curves,samples,bounds = _rounded_route(points,boxes,v["UNVERIFIED_Wiring_Bend_Radius"],diameter,corridor)
    _check(name,samples,boxes,start_allowed,end_allowed,corridor)
    _check_hub_roof(ctx,name,samples,diameter,corridor.get("HUB_BODY"))
    if start["dir"][2] > .99:
        first = curves[0]
        assert first[0] == "line" and abs(first[2][0]-first[1][0])+abs(first[2][1]-first[1][1])<1e-6
        rise = first[2][2]-first[1][2]
        assert 0 < rise <= 10, f"{name}: vertical plug exit {rise} mm"
        ctx.note(f"{name}: vertical plug departure {rise:.3f} mm; short outward fan-out on connector strip; no lid overflight. Motor descent uses actual waist cut-out.")
    else:
        ctx.note(f"{name}: descends through waist beside the plate; main battery run remains below the plate and motors.")
    return curves,samples,bounds

def build(ctx):
    _require(ctx)
    for key, value, _, _, _ in PARAMS:
        if not math.isfinite(ctx.v[key]) or ctx.v[key] <= 0:
            raise RuntimeError(f"wiring: {key} must be finite and positive")
    if ctx.v["UNVERIFIED_Wiring_Plug_Straight"] < 8.0:
        raise RuntimeError("wiring: plug straight length must be >= 8 mm")
    assert ctx.v["UNVERIFIED_Wiring_Max_Z_Above_Hub"] <= 8, "cable ceiling allowance must be <= 8 mm"
    assert ctx.v["UNVERIFIED_Wiring_Plate_Clearance"] >= 1, "plate clearance must be >= 1 mm"

    # Plan all cables first: a blocked connector must fail before any sweeps.
    specs, planned = [], []
    for corner, row in params.CORNERS.items():
        encoder, port = row[2], row[3]
        child = "Encoder_Cables" if encoder else "Motor_Cables"
        key = "UNVERIFIED_Wiring_Encoder_Diameter" if encoder else "UNVERIFIED_Wiring_Motor_Diameter"
        end = f"ENCODER_CONN_{corner}" if encoder else f"MOTOR_TERM_{corner}"
        name = f"CBL_{port}_to_Motor_{corner}"
        specs.append((child,name,f"HUB_PORT_{port}",end,ctx.v[key],("HUB_BODY",),(f"MOTOR_{corner}",)))
    name = "CBL_DC5521_to_Battery_2S"
    specs.append(("Battery_Cable",name,"BATTERY_HUB_PLUG_LEAD","BATTERY_LEAD_EXIT",
                  ctx.v["UNVERIFIED_Wiring_Battery_Diameter"],("HUB_BODY","PWR_ACCESS"),("BATTERY","BATTERY_POWER_PIGTAIL")))
    reserved = {}
    gap = ctx.v["UNVERIFIED_Wiring_Cable_Gap"]
    for child,name,start,end,diameter,sa,ea in specs:
        boxes = {k:_inflate(box,diameter/2) for k,box in ctx.keepouts.items()}
        reserved[name] = []
        for key,allowed in ((start,sa),(end,ea)):
            p = ctx.anchors[key]["p"]
            q = _escape(ctx.anchors[key],key,boxes,allowed,
                        ctx.v["UNVERIFIED_Wiring_Plug_Straight"],ctx.v["UNVERIFIED_Wiring_Clearance"])
            smooth_boxes = {k:_inflate(box,ctx.v["UNVERIFIED_Wiring_Clearance"]*.5) for k,box in boxes.items()}
            q = _extend_escape(ctx.anchors[key],key,q,smooth_boxes,ctx.v["UNVERIFIED_Wiring_Clearance"])
            reserved[name].append(_inflate((tuple(min(p[i],q[i]) for i in range(3)),
                                            tuple(max(p[i],q[i]) for i in range(3))),diameter/2+gap))
    occupied = {}
    for child,name,start,end,diameter,sa,ea in specs:
        obstacles = occupied | {f"RESERVED_{other}_{j}":box for other,ls in reserved.items()
                                if other != name for j,box in enumerate(ls)}
        curves,samples,bounds = _plan(ctx,name,start,end,diameter,sa,ea,obstacles)
        _check_plate(ctx,name,samples,diameter)
        for j,box in enumerate(bounds):
            occupied[f"CABLE_{name}_{j}"] = _inflate(box,diameter/2+gap+.05)
        planned.append((child,name,curves,diameter,"user_project_wiring"))

    top = ctx.add(None, "05_Wiring")
    children = {name: ctx.add(top, name) for name in
                ("Motor_Cables", "Encoder_Cables", "Battery_Cable", "Grove_Port_References")}
    max_cable_z = -float("inf")
    ceiling = ctx.keepouts["HUB_BODY"][1][2]+ctx.v["UNVERIFIED_Wiring_Max_Z_Above_Hub"]
    for child, name, curves, diameter, mapping_source in planned:
        feature = _sweep_route(children[child].component, curves, diameter, name)
        if feature.bodies.count != 1:
            raise RuntimeError(f"wiring: {name} must have exactly one swept body")
        body = feature.bodies.item(0)
        measured_z = body.boundingBox.maxPoint.z*10
        assert measured_z <= ceiling+1e-6, f"{name}: actual cable solid Z {measured_z:.3f} > {ceiling:.3f} mm"
        max_cable_z = max(max_cable_z,measured_z)
        util.tag(body,"measured_max_z_mm",measured_z)
        util.tag(body, "mapping_source", mapping_source)
        util.tag(body, "status", "PRELIMINARY")
        util.tag(body, "collision_check", "tangent arc/line route; sampled radius-inflated keepouts and earlier cables; Fusion interference required")
        util.color(body, (35, 35, 40) if child != "Battery_Cable" else (155, 35, 30), "ORC_" + child)
    ctx.note(f"Wiring Rework 2: actual maximum cable solid Z={max_cable_z:.3f} mm; ceiling={ceiling:.3f} mm; top plug exits <=10 mm; actual Beam X metal clearance >=1 mm.")
    print(f"[wiring] max cable Z={max_cable_z:.3f} mm; allowed={ceiling:.3f} mm")

    comp = children["Grove_Port_References"].component
    for i in range(1, 9):
        anchor = ctx.anchors[f"HUB_PORT_GROVE_{i}"]
        # Label is supplied by electronics, so preserve its note rather than guessing order.
        match = re.search(r"\b(A0|A1|D3/D4|D5/D6|D7/D8|I2C1|I2C2|I2C3)\b", anchor["note"])
        if match is None:
            raise RuntimeError(f"wiring: HUB_PORT_GROVE_{i} note is missing its printed label")
        label = match.group(1).replace("/", "_")
        sk = util.sketch(comp, name=f"GROVE_{i}_{label}_free")
        p = tuple(anchor["p"])
        q = _add(p, _unit(anchor, f"HUB_PORT_GROVE_{i}"), 30.0)
        line = sk.sketchCurves.sketchLines.addByTwoPoints(
            util.sk_pt(sk, *p, flat=False), util.sk_pt(sk, *q, flat=False))
        line.isConstruction = True
        # Start sketch point is the mouth reference (no duplicate coincident point).
        util.tag(line.startSketchPoint, "role", "port_mouth")
        util.tag(sk, "port_note", anchor["note"])
        sk.isLightBulbOn = True
    ctx.note("Cable geometry is not proof of electrical correctness. M1/M2/E1/E2 are user project wiring; "
             "E1/E2 each carry power and encoder in one six-wire cable. Battery barrel/5521 mating is image-derived; verify actual plug. "
             "Grove ports remain free. Tangent line/arc cable solids require final Fusion interference review.")

