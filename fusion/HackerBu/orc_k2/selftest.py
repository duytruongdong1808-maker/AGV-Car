"""Smoke test for util helpers (builds and deletes a throwaway component)."""
import math
from . import util


def run():
    util.delete_top("ZZ_SelfTest")
    a = util.add_component(None, "ZZ_SelfTest")
    b = util.add_component(a, "ZZ_Child")
    c = util.add_component(a, "ZZ_Wheel")
    util.box(b.component, (-10, -10, 0), (10, 10, 5), name="base")
    util.cylinder(c.component, (0, 0, 20), (0, 30, 20), 8, name="ycyl")
    util.cylinder(c.component, (0, 0, 40), (10, 10, 50), 3, name="slant")
    sk = util.sketch(b.component, "XY", name="plate")
    util.rect(sk, (-30, -20, 0), (30, 20, 0))
    util.circle(sk, (0, 0, 0), 3)
    util.slot(sk, (10, 5, 0), (20, 5, 0), 3)
    util.extrude(b.component, util.outer_profile(sk), 2.0, start=-5.0, name="plate")
    ax = util.axis_line(c.component, (0, 0, 20), (0, 30, 20), name="ax")
    util.circular_pattern(c.component, [c.component.bRepBodies.itemByName("slant")], ax, 4)
    util.sweep_circle(b.component, [(-20, 0, 6), (0, 10, 15), (20, 0, 6)], 2.0, name="cable")
    util.rigid(b, a.childOccurrences.item(0) if False else b, "noop") if False else None
    util.revolute(c, b, (0, 15, 20), "Y", "J_test")
    jo = util.joint_origin(b, (1, 2, 3), "frame_test")
    util.color(b.component.bRepBodies.item(0), (200, 30, 30), "ZZ_red")
    out = []
    for occ in (b, c):
        for i in range(occ.component.bRepBodies.count):
            bd = occ.component.bRepBodies.item(i)
            bb = bd.boundingBox
            out.append((bd.name, round(bd.volume * 1000, 1),
                        [round(v * 10, 2) for v in (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z, bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]))
    j = [x for x in util.target_design().rootComponent.allAsBuiltJoints if x.name == "J_test"][0]
    out.append(("joint", j.jointMotion.objectType, j.occurrenceOne.fullPathName, j.occurrenceTwo.fullPathName))
    out.append(("jo", jo.name, [round(v * 10, 2) for v in jo.geometry.origin.asArray()]))
    return out
