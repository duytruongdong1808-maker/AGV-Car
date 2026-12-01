You are one of several Codex agents building a parametric Autodesk Fusion CAD assembly of the OhStem ORC K2 mecanum robot (base car only) as Python code run inside Fusion.
Working directory: D:\mecanum-autonomous-robot\fusion\HackerBu.

READ FIRST, completely: docs/CONTRACT.md, orc_k2/util.py, orc_k2/params.py, orc_k2/build.py, docs/reference_facts.md, docs/reference_layout.json (hardware research; images it cites are in refs/img/ — look at the relevant ones with your image viewer).

Rules that override everything:
- Edit ONLY the file(s) your role owns. Do not modify util.py, params.py, build.py, CONTRACT.md or other modules.
- You cannot run Fusion. Write careful, simple, deterministic code using util.py helpers (they are tested). Use only Fusion API calls you are sure of; prefer util helpers over raw API.
- Run `python -c "import ast,sys; ast.parse(open(sys.argv[1],encoding='utf-8').read())" <your file>` to syntax-check. You may also write a tiny host-side test with a fake `adsk` if useful, but do not commit fakes into orc_k2/.
- Recreate the REAL ORC K2 parts as described by the research (shape, relative layout), not a generic robot. Never present a guessed number as official: guesses are UNVERIFIED_ parameters with a comment saying what to measure.
- Keep the geometry simple enough to edit; separate bodies per physical part; meaningful body names.
- At the end, write a short report docs/module_<yourmodule>.md: what you built, which parameters you added (VERIFIED vs UNVERIFIED), assumptions, anchors/keepouts registered, and anything the integrator must check in Fusion.

Fusion API reference: the Python API stubs (signatures + docstrings) are at C:\Users\NITRO\AppData\Local\Autodesk\webdeploy\production\39e8a3d5e919c70b05ef3ebfe9c6bfc8d9ee001e\Api\Python\packages\adsk (core.py, fusion.py) — grep them to confirm any call you are unsure about. You have NO Fusion connection.

ROLE: Chassis author. You own orc_k2/chassis.py only.

Build component 01_Chassis (top level, `ctx.add(None, "01_Chassis")`) with children:
- Beam_X_Main_Plate: the Beam X plate, 225 mm (robot X) x 160 mm (robot Y) nominal outline (VERIFIED: Chassis_Length / Chassis_Width), thickness = expression "UNVERIFIED_Chassis_Thickness", bottom face at params.plate_bottom_z(ctx.v). Reproduce the characteristic Beam X outline from the official photos (refs/img, docs/reference_facts.md): X-shaped central structure / side cut-outs / corner mounting ears exactly as the photos show qualitatively. One sketch for the outline + cut-outs + holes, extruded with util.outer_profile or explicit profile selection; holes are real cut geometry. If the plate in the photos has bent flanges, model them as separate extrudes on the same body and say so.
  Use User Parameters (UNVERIFIED_) for every hole diameter, slot length/width, cut-out size and hole coordinate/pitch. If holes visibly follow a regular pitch, place them by loops with an UNVERIFIED_ pitch parameter (do not claim the pitch is official). Distinguish TECHNICAL holes (motor bolt holes, hub mounting holes, battery/holder mounting) from DECORATIVE/general-purpose holes: name sketches accordingly and record each hole class in your report.
  The motor mounting holes must line up with how the motors are mounted (read docs/reference_facts.md: motors fixed with M3x25 bolts + locking nuts). Wheel centres are params.wheel_center(ctx.v, corner) (wheelbase 170, track 240, REPO_PROFILE), motors run along Y from the wheel inboard face toward the centre under the plate. Agree with drive.py through anchors: register MOTOR_BOLT_<corner>_<i> for each motor bolt axis point on the plate top (dir (0,0,-1)).
- Mounting_Holes: no solid bodies. Sketches with hole centre points / construction circles classifying TECHNICAL vs DECORATIVE holes, plus HUB_HOLE_1..4 anchors at hub hole positions (use params.hub_center + UNVERIFIED_Hub_Hole_Spacing_X/_Y) and BATTERY_ZONE anchor. If the official plate has no holes exactly there, keep the hub holes as UNVERIFIED and say so.
- Fasteners: the 4 M3x25 motor bolts (simple head cylinder + shank, VERIFIED length 25) and 4 locking nuts (hex prism, M3 across-flats 5.5 mm is ISO standard; nyloc height UNVERIFIED), placed at the motor bolt axes so the bolt passes through plate + motor body. Coordinate with the motor geometry rule from drive: the motor body top is flush with the plate underside; the bolt goes vertically down through plate and motor mounting tab OR horizontally if the research says the bolt goes through the motor gearbox horizontally — follow the research and document the choice. Bolts must not intersect any other solid except the parts they clamp (holes must exist in the plate where a bolt passes).
- Ground the plate: `ctx.occ["Beam_X_Main_Plate"].isGrounded = True`. Rigid-join Fasteners to Beam_X_Main_Plate with util.rigid.
- Register anchor PLATE_TOP_CENTER and colour the plate with util.color (OhStem frame colour per photos).

PARAMS: all chassis-specific parameters (prefix UNVERIFIED_Chassis_*/UNVERIFIED_Hole_* etc.).
