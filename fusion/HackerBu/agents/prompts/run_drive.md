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

ROLE: Drive-system author. You own orc_k2/drive.py only. This is the hardest module — be meticulous with 3D vector math.

Build two top-level components (build order: chassis already ran, so ctx.occ["Beam_X_Main_Plate"] and the MOTOR_BOLT_* anchors exist):

02_Motor_Assemblies with children Motor_FL, Motor_FR, Motor_RL, Motor_RR, Motor_Mounts, Shaft_Couplers.
- Motor form factor per docs/reference_facts.md (e.g. yellow TT gearbox vs metal JGA25 etc.). Each motor: gearbox body, DC motor can, output shaft (UNVERIFIED_Shaft_Diameter), mounting features (bolt holes/tabs that the chassis M3x25 bolts pass through — use the MOTOR_BOLT_<corner>_<i> anchors so holes are coaxial), lead-exit region (small terminal tabs) and for RL/RR (encoder motors per params.CORNERS) an encoder section (disc/PCB + connector). Use shared params UNVERIFIED_Motor_Body_Length/Width/Height and add your own UNVERIFIED_ params for everything else.
- Geometry rule: output shaft axis is world Y, coaxial with the wheel centre params.wheel_center(ctx.v, corner); the motor body lies under the plate with its top flush with params.plate_bottom_z(ctx.v) (if the real shaft is offset inside the gearbox, model that offset with an UNVERIFIED_ parameter), extending inboard from the coupler. Left and right motors are mirror images (a left motor's shaft points +Y, right motor's −Y). The motor bodies must not intersect each other, the plate, the battery zone (params.battery_center, UNVERIFIED_Battery_* sizes, if UNVERIFIED_Battery_Mount=0 it sits under the plate between the axles) or the wheels.
- Shaft_Couplers: one coupler body per corner between gearbox face and wheel hub (UNVERIFIED_Coupler_Length), coaxial.
- Motor_Mounts: only if the research shows a separate bracket; otherwise create the component with a sketch documenting that the motor bolts directly to the plate (no bodies) and say so.
- Joints: util.rigid(Motor_<c>, Beam_X_Main_Plate, "J_Motor_<c>_Fixed"); couplers rigid to their wheel (they rotate with it).

03_Mecanum_Wheels with children Wheel_FL, Wheel_FR, Wheel_RL, Wheel_RR.
- Diameter expression Wheel_Diameter (60, VERIFIED), width UNVERIFIED_Wheel_Width (REPO_PROFILE 40). Hub with bore for the coupler, two side plates/rims, and inclined rollers: roller count = parameter UNVERIFIED_Roller_Count (use the number counted from the official photo, still labelled UNVERIFIED unless text states it), roller angle UNVERIFIED_Roller_Angle (45 deg nominal). Model ONE roller (barrel via util.revolve of an arc/line profile, or util.cylinder if you keep it simple — say which) at the top of the wheel and util.circular_pattern it around the wheel axis (util.axis_line through the wheel centre along Y). Rollers must lie within the wheel envelope (outer contact radius = Wheel_Diameter/2) and must not intersect the hub plates more than a nominal axle contact — prefer tiny clearance.
- Roller handedness: the roller axis is the wheel axis (Y) rotated by ±Roller_Angle about the local radial direction. At the TOP of the wheel (radial = +Z) the roller axis is (s*sin(a), cos(a), 0) with s = ±1. OhStem's rule: viewed from the top the rollers of the four wheels form an X. With front = +X up the page and left = +Y, an X means the TOP rollers of FL and RR are parallel to direction (+1,+1,0)·(1/√2) ("\" on a top-view sketch with front up) and the TOP rollers of FR and RL parallel to (+1,−1,0)/√2 — unless docs/reference_facts.md describes the official image differently, in which case follow the official image and explain. Make the handedness a per-corner table in your code, tag each wheel body with util.tag(..., "roller_handedness", "...") and register in your report a verification method (dot product of a top roller axis with (1,1,0)).
- Joints: util.revolute(Wheel_<c>, Motor_<c>, wheel_center, "Y", "J_Wheel_<c>_Rev").
- Anchors: WHEEL_CENTER_<c>, MOTOR_TERM_<c> (power-lead exit, dir pointing away from motor), ENCODER_CONN_<c> for RL/RR. Keepouts: WHEEL_<c> (wheel bbox + 3 mm), MOTOR_<c>, SHAFT_<c>.
- Colours: OhStem colours from photos.
