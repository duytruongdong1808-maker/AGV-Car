"""PHASE 7 exports: Fusion archive (.f3d), assembly STEP, one STL per component."""

import json
import os
import re

import adsk.fusion

from . import util

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(HERE, "exports")
NAME = "ORC_K2_Mecanum_AGV"


def _safe(s):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", s)


def run():
    design = util.find_target_design(activate=True)
    util.target_design()
    em = design.exportManager
    stl_dir = os.path.join(OUT, "stl")
    os.makedirs(stl_dir, exist_ok=True)
    done = {}

    f3d = os.path.join(OUT, f"{NAME}.f3d")
    done["f3d"] = (f3d, em.execute(em.createFusionArchiveExportOptions(f3d)))
    step = os.path.join(OUT, f"{NAME}.step")
    done["step"] = (step, em.execute(em.createSTEPExportOptions(step, design.rootComponent)))

    stls = []
    for occ in design.rootComponent.allOccurrences:
        if occ.component.bRepBodies.count == 0:
            continue
        path = os.path.join(stl_dir, _safe(occ.fullPathName.replace("+", "__").replace(":1", "")) + ".stl")
        opt = em.createSTLExportOptions(occ, path)
        opt.isBinaryFormat = True
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
        ok = em.execute(opt)
        stls.append({"occurrence": occ.fullPathName, "file": os.path.relpath(path, HERE), "ok": bool(ok),
                     "bytes": os.path.getsize(path) if os.path.exists(path) else 0})
    done["stl"] = stls
    for k in ("f3d", "step"):
        p, ok = done[k]
        done[k] = {"file": os.path.relpath(p, HERE), "ok": bool(ok), "bytes": os.path.getsize(p) if os.path.exists(p) else 0}
    with open(os.path.join(HERE, "docs", "exports.json"), "w", encoding="utf-8") as f:
        json.dump(done, f, indent=2)
    return done
