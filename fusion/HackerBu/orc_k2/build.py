"""ORC K2 assembly build runner.

Run from the Fusion MCP script tool (or Fusion's Scripts dialog):

    import sys, importlib
    sys.path.insert(0, r"D:\\mecanum-autonomous-robot\\fusion\\HackerBu")
    import orc_k2.build as b; importlib.reload(b)
    def run(_):
        b.run(new=False)

Every run deletes the six top-level assembly components of the marked
ORC_K2_Mecanum_AGV design and rebuilds them, so the result never depends on
leftovers from a previous attempt. Other open documents are never touched.
"""

import importlib
import json
import os

from . import params, util

DESIGN_NAME = "ORC_K2_Mecanum_AGV"
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# (top-level component, module name) in build order
STAGES = [
    ("01_Chassis", "chassis"),
    ("02_Motor_Assemblies", "drive"),       # drive also builds 03_Mecanum_Wheels
    ("03_Mecanum_Wheels", None),
    ("04_Electronics", "electronics"),
    ("05_Wiring", "wiring"),
    ("06_Reference_Geometry", "reference"),
    ("07_LiDAR_AsBuilt", "lidar_asbuilt"),
    # ("07_LiDAR_Mount", "lidar_mount"),    # Switch back by replacing the as-built entry above.
    ("08_Conveyor", "conveyor"),
]


def _modules(upto=None):
    mods = []
    for top, modname in STAGES:
        if modname:
            m = importlib.import_module(f"orc_k2.{modname}")
            importlib.reload(m)
            mods.append((top, m))
        if upto and top == upto:
            break
    return mods


def run(new=False, upto=None, reset_params=False):
    importlib.reload(params)
    importlib.reload(util)
    design = util.find_target_design(activate=True)
    if design is None:
        if not new:
            raise RuntimeError("ORC_K2 design not open; call run(new=True) to create it")
        design = util.new_design(DESIGN_NAME)
    util.target_design()  # guard: active doc must be the marked design

    mods = _modules(upto)
    plist = list(params.SHARED)
    for _, m in mods:
        plist += list(getattr(m, "PARAMS", []))
    util.ensure_params(design, plist, reset=reset_params)

    for top, _ in reversed(STAGES):
        util.delete_top(top)

    ctx = util.Ctx(design)
    for top, m in mods:
        m.build(ctx)
        print(f"[build] {m.__name__} ok")

    summary = {
        "anchors": ctx.anchors,
        "keepouts": ctx.keepouts,
        "notes": ctx.notes,
        "occurrences": sorted(ctx.occ.keys()),
    }
    with open(os.path.join(HERE, "docs", "build_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"[build] done: {len(ctx.occ)} occurrences, {len(ctx.anchors)} anchors, {len(ctx.notes)} notes")
    return ctx


def run_stage_logged(top_name, reset_params=False):
    """run_stage that also writes the outcome/traceback to docs/stage_log.txt.

    Long stages outlive the MCP call timeout; the log is how the result is read
    afterwards. The exception is re-raised unchanged.
    """
    import time
    import traceback
    log = os.path.join(HERE, "docs", "stage_log.txt")
    with open(log, "w", encoding="utf-8") as f:
        f.write(f"start {top_name} {time.strftime('%H:%M:%S')}\n")
    try:
        ctx = run_stage(top_name, reset_params)
    except Exception:
        with open(log, "a", encoding="utf-8") as f:
            f.write(f"FAILED {time.strftime('%H:%M:%S')}\n{traceback.format_exc()}")
        raise
    with open(log, "a", encoding="utf-8") as f:
        f.write(f"OK {time.strftime('%H:%M:%S')}\n" + "\n".join(ctx.notes) + "\n")
    return ctx


def run_stage(top_name, reset_params=False):
    """Rebuild one top-level stage on top of an already-built robot.

    Earlier stages' anchors/keepouts come from docs/build_summary.json (written by
    the last full run) and ctx.occ is re-populated from the existing occurrences.
    """
    importlib.reload(params)
    importlib.reload(util)
    design = util.find_target_design(activate=True)
    util.target_design()
    modname = dict(STAGES)[top_name]
    m = importlib.import_module(f"orc_k2.{modname}")
    importlib.reload(m)
    util.ensure_params(design, list(params.SHARED) + list(getattr(m, "PARAMS", [])), reset=reset_params)
    util.delete_top(top_name)
    ctx = util.Ctx(design)
    with open(os.path.join(HERE, "docs", "build_summary.json"), encoding="utf-8") as f:
        prev = json.load(f)
    for k, a in prev["anchors"].items():
        ctx.anchor(k, a["p"], a["dir"], a.get("note", ""))
    for k, (a, b) in prev["keepouts"].items():
        ctx.keepout(k, a, b)
    for occ in design.rootComponent.allOccurrences:
        ctx.occ[occ.component.name] = occ
    m.build(ctx)
    print(f"[build] stage {top_name} ok; notes: {len(ctx.notes)}")
    return ctx
