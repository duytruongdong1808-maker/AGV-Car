"""Independent read-only validation of the ORC K2 assembly (PHASE 6).

Does not import any builder module: it inspects whatever is in the marked
design and writes docs/validation.json. Safe to run as a readOnly script.
"""

import json
import math
import os

import adsk.core
import adsk.fusion

from . import params, util

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

EXPECTED_TREE = {
    "01_Chassis": ["Beam_X_Main_Plate", "Mounting_Holes", "Fasteners"],
    "02_Motor_Assemblies": ["Motor_FL", "Motor_FR", "Motor_RL", "Motor_RR", "Motor_Mounts", "Shaft_Couplers"],
    "03_Mecanum_Wheels": ["Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"],
    "04_Electronics": ["ORC_Control_Hub", "Hub_Connectors", "Hub_Mounting_Standoffs", "Battery_2S", "Battery_Holder"],
    "05_Wiring": ["Motor_Cables", "Encoder_Cables", "Battery_Cable", "Grove_Port_References"],
    "06_Reference_Geometry": ["Robot_Coordinate_Frame", "Wheel_Axes", "Mounting_Reference_Planes"],
}
EXPECTED_FRAMES = ["base_link", "front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel", "imu_link"]
# OhStem assembly image k2-lapbanhxe1: top roller slant, front = page top.
# "\" <=> axis x*y > 0 in REP-103 coordinates; "/" <=> x*y < 0.
EXPECTED_SLANT = {"FL": "\\", "FR": "/", "RL": "/", "RR": "\\"}


def _mm_box(bb):
    return [round(v * 10.0, 2) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z,
                                         bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]


def _occ_path(occ):
    return occ.fullPathName


def _children(occ):
    return [occ.childOccurrences.item(i) for i in range(occ.childOccurrences.count)]


def _roller_axis(body):
    for i in range(body.faces.count):
        g = body.faces.item(i).geometry
        if isinstance(g, adsk.core.Cylinder) or g.objectType == adsk.core.Cylinder.classType():
            return adsk.core.Cylinder.cast(g).axis, "cylinder_face"
    pp = body.physicalProperties
    _, m1, m2, m3 = pp.getPrincipalMomentsOfInertia()
    _, a1, a2, a3 = pp.getPrincipalAxes()
    ms, axes = [m1, m2, m3], [a1, a2, a3]
    # axisymmetric part: the distinct moment belongs to the symmetry axis
    diffs = [abs(ms[i] - ms[(i + 1) % 3]) + abs(ms[i] - ms[(i + 2) % 3]) - abs(ms[(i + 1) % 3] - ms[(i + 2) % 3]) for i in range(3)]
    return axes[diffs.index(max(diffs))], "principal_axes"


def run(check_interference=True):
    design = util.find_target_design(activate=False)
    if design is None:
        raise RuntimeError("ORC_K2 design not open")
    root = design.rootComponent
    rep = {"errors": [], "warnings": []}
    err, warn = rep["errors"].append, rep["warnings"].append

    # --- component tree ---
    tops = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    tree = {}
    for top, kids in EXPECTED_TREE.items():
        occ = tops.get(top)
        if occ is None:
            err(f"missing top component {top}")
            continue
        names = [c.component.name for c in _children(occ)]
        tree[top] = names
        for k in kids:
            if k not in names:
                err(f"missing {top}/{k}")
    rep["tree"] = tree
    rep["component_count"] = design.allComponents.count - 1

    # --- bodies ---
    bodies, per_comp, meshes = [], {}, 0
    for occ in root.allOccurrences:
        comp = occ.component
        meshes += comp.meshBodies.count
        n = 0
        for i in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(i)
            if not b.isSolid:
                warn(f"non-solid body {occ.fullPathName}/{b.name}")
            bodies.append((occ, b.createForAssemblyContext(occ)))
            n += 1
        per_comp[comp.name] = n
    rep["body_count"] = len(bodies)
    rep["bodies_per_component"] = per_comp
    rep["mesh_bodies"] = meshes
    if meshes:
        err(f"{meshes} mesh bodies present")
    for top, kids in EXPECTED_TREE.items():
        for k in kids:
            if k in ("Mounting_Holes", "Grove_Port_References", "Robot_Coordinate_Frame", "Wheel_Axes",
                     "Mounting_Reference_Planes", "Motor_Mounts"):
                continue
            if per_comp.get(k, 0) == 0:
                err(f"{k} has no solid bodies")

    # --- timeline health ---
    bad = []
    tl = design.timeline
    for i in range(tl.count):
        it = tl.item(i)
        if it.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
            bad.append(f"{it.name}: {it.errorOrWarningMessage}")
    rep["timeline_items"] = tl.count
    rep["timeline_unhealthy"] = bad
    if bad:
        err(f"{len(bad)} unhealthy timeline items")

    # --- joints ---
    joints = []
    for j in root.allAsBuiltJoints:
        jm = j.jointMotion
        info = {"name": j.name, "type": jm.objectType.split("::")[-1],
                "one": j.occurrenceOne.fullPathName if j.occurrenceOne else None,
                "two": j.occurrenceTwo.fullPathName if j.occurrenceTwo else None,
                "health": str(j.timelineObject.healthState if j.timelineObject else None)}
        if isinstance(jm, adsk.fusion.RevoluteJointMotion) or "Revolute" in jm.objectType:
            ax = adsk.fusion.RevoluteJointMotion.cast(jm).rotationAxisVector
            info["axis"] = [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)]
        joints.append(info)
    for j in root.allJoints:
        joints.append({"name": j.name, "type": j.jointMotion.objectType.split("::")[-1], "kind": "joint"})
    rep["joints"] = joints
    rev = [j for j in joints if j["type"] == "RevoluteJointMotion"]
    rig = [j for j in joints if j["type"] == "RigidJointMotion"]
    rep["joint_summary"] = {"revolute": len(rev), "rigid": len(rig)}
    for c in params.CORNERS:
        hit = [j for j in rev if f"Wheel_{c}" in (j["one"] or "") or f"Wheel_{c}" in (j["two"] or "")]
        if len(hit) != 1:
            err(f"expected 1 revolute joint for Wheel_{c}, found {len(hit)}")
        elif "axis" in hit[0] and abs(abs(hit[0]["axis"][1]) - 1.0) > 1e-3:
            err(f"Wheel_{c} revolute axis not along Y: {hit[0]['axis']}")
        if not any(f"Motor_{c}" in ((j["one"] or "") + (j["two"] or "")) for j in rig):
            err(f"Motor_{c} has no rigid joint")
    grounded = [o.fullPathName for o in root.allOccurrences if o.isGrounded]
    rep["grounded"] = grounded

    # --- dimensions ---
    v = util.read_params(design)
    dims = {}
    def bbox_of(name):
        for occ in root.allOccurrences:
            if occ.component.name == name and occ.component.bRepBodies.count:
                bb = None
                for i in range(occ.component.bRepBodies.count):
                    b = occ.component.bRepBodies.item(i).createForAssemblyContext(occ).boundingBox
                    if bb is None:
                        bb = b.copy()
                    else:
                        bb.combine(b)
                return _mm_box(bb)
        return None
    for name in ["Beam_X_Main_Plate", "ORC_Control_Hub", "Battery_2S"] + [f"Wheel_{c}" for c in params.CORNERS] + [f"Motor_{c}" for c in params.CORNERS]:
        dims[name] = bbox_of(name)
    rep["bbox_mm"] = dims
    pb = dims.get("Beam_X_Main_Plate")
    if pb:
        L, W = pb[3] - pb[0], pb[4] - pb[1]
        rep["plate_extent_mm"] = [round(L, 2), round(W, 2), round(pb[5] - pb[2], 2)]
        if abs(L - v["Chassis_Length"]) > 0.5 or abs(W - v["Chassis_Width"]) > 0.5:
            err(f"plate extent {L:.1f} x {W:.1f} != {v['Chassis_Length']} x {v['Chassis_Width']}")
    for c in params.CORNERS:
        wb = dims.get(f"Wheel_{c}")
        if not wb:
            continue
        d = max(wb[3] - wb[0], wb[5] - wb[2])
        cx, cy, cz = params.wheel_center(v, c)
        ctr = ((wb[0] + wb[3]) / 2, (wb[1] + wb[4]) / 2, (wb[2] + wb[5]) / 2)
        if abs(d - v["Wheel_Diameter"]) > 1.0:
            warn(f"Wheel_{c} bbox diameter {d:.2f} vs {v['Wheel_Diameter']}")
        if math.dist(ctr, (cx, cy, cz)) > 1.0:
            err(f"Wheel_{c} centre {tuple(round(x, 2) for x in ctr)} != {(cx, cy, cz)}")
        if wb[2] < -0.05:
            err(f"Wheel_{c} below ground z={wb[2]}")

    # --- roller handedness ---
    slant = {}
    for c in params.CORNERS:
        occ = next((o for o in root.allOccurrences if o.component.name == f"Wheel_{c}"), None)
        if occ is None:
            continue
        rollers = []
        for i in range(occ.component.bRepBodies.count):
            b = occ.component.bRepBodies.item(i)
            if "roller" in b.name.lower():
                rollers.append(b.createForAssemblyContext(occ))
        if not rollers:
            err(f"Wheel_{c}: no bodies named *roller*")
            continue
        top = max(rollers, key=lambda b: b.physicalProperties.centerOfMass.z)
        axis, how = _roller_axis(top)
        prod = axis.x * axis.y
        got = "\\" if prod > 0 else "/"
        ang = math.degrees(math.acos(min(1.0, abs(axis.y) / max(1e-9, math.sqrt(axis.x ** 2 + axis.y ** 2 + axis.z ** 2)))))
        slant[c] = {"rollers": len(rollers), "top_axis": [round(axis.x, 3), round(axis.y, 3), round(axis.z, 3)],
                    "method": how, "slant": got, "expected": EXPECTED_SLANT[c],
                    "angle_to_wheel_axis_deg": round(ang, 1)}
        if got != EXPECTED_SLANT[c]:
            err(f"Wheel_{c} top roller slant {got} != expected {EXPECTED_SLANT[c]}")
    rep["roller_check"] = slant
    if len({s["slant"] for s in slant.values()}) < 2 and slant:
        err("all wheels have the same roller direction")

    # --- frames ---
    jos = {}
    for comp in design.allComponents:
        for i in range(comp.jointOrigins.count):
            jo = comp.jointOrigins.item(i)
            jos[jo.name] = [round(x * 10, 2) for x in jo.geometry.origin.asArray()]
    rep["frames"] = jos
    for f in EXPECTED_FRAMES:
        if f not in jos:
            err(f"missing frame {f}")
    for c, (_, _, _, _, frame) in params.CORNERS.items():
        if frame in jos and math.dist(jos[frame], params.wheel_center(v, c)) > 0.5:
            err(f"frame {frame} at {jos[frame]} != wheel centre {params.wheel_center(v, c)}")

    # --- parameters ---
    plist = []
    for i in range(design.userParameters.count):
        p = design.userParameters.item(i)
        plist.append({"name": p.name, "expression": p.expression, "comment": p.comment})
    rep["parameters"] = plist
    unv = [p["name"] for p in plist if p["name"].startswith("UNVERIFIED_")]
    rep["param_summary"] = {"total": len(plist), "unverified": len(unv), "verified": len(plist) - len(unv)}
    for p in plist:
        if not p["name"].startswith("UNVERIFIED_") and "[VERIFIED]" not in p["comment"] and "STANDARD" not in p["comment"]:
            warn(f"parameter {p['name']} is not UNVERIFIED_ but comment lacks [VERIFIED]: {p['comment'][:60]}")
    for name, val in (("Chassis_Length", 225.0), ("Chassis_Width", 160.0), ("Wheel_Diameter", 60.0)):
        if abs(v.get(name, -1) - val) > 1e-6:
            err(f"{name} = {v.get(name)} expected {val}")

    # --- interference ---
    if check_interference:
        oc = adsk.core.ObjectCollection.create()
        for _, b in bodies:
            oc.add(b)
        inp = design.createInterferenceInput(oc)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)
        hits = []
        for i in range(res.count):
            r = res.item(i)
            e1, e2 = r.entityOne, r.entityTwo
            vol = r.interferenceBody.volume * 1000.0 if r.interferenceBody else None
            def nm(e):
                b = adsk.fusion.BRepBody.cast(e)
                return f"{b.assemblyContext.fullPathName}/{b.name}" if b and b.assemblyContext else str(e)
            hits.append({"a": nm(e1), "b": nm(e2), "volume_mm3": round(vol, 3) if vol is not None else None})
        hits.sort(key=lambda h: -(h["volume_mm3"] or 0))
        rep["interference"] = hits
        if hits:
            err(f"{len(hits)} interferences (largest {hits[0]['a']} x {hits[0]['b']} {hits[0]['volume_mm3']} mm3)")

    with open(os.path.join(HERE, "docs", "validation.json"), "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=2, ensure_ascii=False)
    return rep
