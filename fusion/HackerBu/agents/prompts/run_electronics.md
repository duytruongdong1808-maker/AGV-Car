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

ROLE: Electronics author. You own orc_k2/electronics.py only. Chassis and drive have already been built when your build(ctx) runs.

Build top-level 04_Electronics with children ORC_Control_Hub, Hub_Connectors, Hub_Mounting_Standoffs, Battery_2S, Battery_Holder.
- ORC_Control_Hub: case/PCB outline per official images (shape qualitatively; sizes are UNVERIFIED_Hub_Length/_Width/_Height shared params unless the research found printed dimensions — then add VERIFIED params and say which image). Underside at params.hub_center(ctx.v) z, centred at its x,y. Orientation on the robot per research (which edge faces front); if unknown, choose USB-C facing a side that is reachable and say it is UNVERIFIED. Mounting holes through the hub at UNVERIFIED_Hub_Hole_Spacing_X/_Y matching chassis HUB_HOLE_1..4 anchors. BOOT and RESET buttons as small bodies on top.
- Hub_Connectors: separate bodies per connector, named by label: USB_C, PWR_T, PWR_XH, PWR_DC5521, M1..M4 (XH2.0 2-pin housings), E1, E2 (PH2.0 6-pin), S1..S4 (3-pin servo headers), GROVE_1..GROVE_8 (each body name includes its printed label, e.g. GROVE_3_D3? use real labels from research, else GROVE_n with function group digital/analog/I2C). Relative placement (which edge, order along the edge) from the official images as IMAGE_DERIVED; exact positions and pitch UNVERIFIED_ parameters. Use standard connector body sizes where they are public standards (JST XH 2.0 mm pitch, PH 2.0 mm pitch, Grove 4-pin HY2.0 housing, USB-C receptacle ~8.9x3.2 mm) and label those as STANDARD in comments, not as OhStem-verified.
- Register anchors for every port (see CONTRACT: HUB_PORT_*, with dir = plug insertion direction pointing outwards), HUB_BTN_BOOT/RESET, IMU_CENTER (only if the research located the IMU; otherwise put it at hub centre and note UNVERIFIED in the anchor note), HUB_CENTER_TOP, BATTERY_LEAD_EXIT.
- Register keepouts HUB_BODY, USBC_ACCESS (≥35 mm straight out of the USB-C mouth, plug width+10 mm), PWR_ACCESS, GROVE_ACCESS (a volume above/beside the Grove row for plugs), BATTERY.
- Hub_Mounting_Standoffs: 4 standoffs (UNVERIFIED_Hub_Standoff_Height, M3) + 4 screws through the hub into them + nuts/screws under the plate, coaxial with HUB_HOLE_* anchors. Rigid-join hub, connectors, standoffs to Beam_X_Main_Plate.
- Battery_2S (2S 8.4 V 2500 mAh — VERIFIED electrical spec; physical shape per research; sizes UNVERIFIED_Battery_*), at params.battery_center(ctx.v); include its lead + connector body matching the hub power input type the research identifies. Battery_Holder per research (holder/strap/velcro); if unknown, a simple strap bracket clearly tagged PRELIMINARY. Both rigid to the plate. Battery must not intersect motors, wheels, couplers, plate or hub; check against ctx.keepouts MOTOR_* and plate z range and adjust only YOUR parameters (or report if the shared placement is impossible).
- Colours per photos.
