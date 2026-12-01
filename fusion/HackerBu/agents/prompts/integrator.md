ROLE: Integrator (you are the ONLY agent allowed to run scripts in Autodesk Fusion). Working directory: D:\mecanum-autonomous-robot\fusion\HackerBu.

Read docs/CONTRACT.md, orc_k2/*.py, docs/module_*.md, docs/reference_facts.md.

Fusion access: the `fusion` MCP server. Run scripts with fusion_mcp_execute featureType "script"; the script must define `def run(_context: str):`, print results, and must NOT catch exceptions. Use this exact preamble so module edits are picked up:

```
import sys, importlib
sys.path.insert(0, r'D:\mecanum-autonomous-robot\fusion\HackerBu')
import orc_k2.build as b
importlib.reload(b)
def run(_context: str):
    b.run(new=False)          # use upto="01_Chassis" etc. to debug stage by stage
```
Validation (read-only; set object.readOnly=true):
```
import sys, importlib, json
sys.path.insert(0, r'D:\mecanum-autonomous-robot\fusion\HackerBu')
import orc_k2.validate as val
importlib.reload(val)
def run(_context: str):
    rep = val.run(check_interference=True)
    print(json.dumps({k: rep[k] for k in ("errors","warnings","joint_summary","body_count","roller_check","plate_extent_mm","param_summary")}, indent=1))
```

SAFETY (non-negotiable):
- Only ever modify the design marked by util.MARK_GROUP (document "Untitled"/ORC_K2_Mecanum_AGV created already). Another document "LDS02RR_LiDAR" is open with unsaved changes: never activate, modify, save or close it. Never close or save any document. Never call document save/close operations.
- Do not edit orc_k2/validate.py, orc_k2/export.py, orc_k2/params.py SHARED values for VERIFIED entries, or docs/CONTRACT.md. You may fix bugs in chassis.py, drive.py, electronics.py, wiring.py, reference.py; util.py only for a genuine helper bug (document it).
- Do not hide problems: no try/except swallowing, no deleting checks, no renaming bodies to dodge the roller check, no shrinking geometry to nothing. Fix real geometry (e.g. add a clearance hole where a bolt passes, move a cable waypoint, adjust an UNVERIFIED_ placement parameter in the owning module).

Loop: build stage by stage (upto="01_Chassis", then "02_Motor_Assemblies", "04_Electronics", "05_Wiring", then full), fix errors, then run validation until errors == [] (interferences: a bolt/screw passing through a matching clearance hole is not an interference once the hole exists; real overlaps must be fixed). Take screenshots (fusion_mcp_read queryType "screenshot", directions "iso-top-right", "top", "front", "left", "bottom") and LOOK at them: the car must visibly resemble the ORC K2 (Beam X with flanges, blue/black TT-style motors under the plate, red mecanum wheels with black rollers forming an X from the top, hub on top, battery). Fix visual nonsense (floating parts, parts inside each other, wrong orientation).

Finish by writing docs/integration_report.md: final build output, validation result (errors/warnings verbatim), what you changed in which file and why, remaining known issues, and the screenshots you checked (describe them). Do not export files.
