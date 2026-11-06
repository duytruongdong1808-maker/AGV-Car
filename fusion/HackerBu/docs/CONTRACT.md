# ORC K2 Fusion build — module contract

Package: `orc_k2/` (Python, Autodesk Fusion API, Fusion's embedded Python 3.14).
Runner: `orc_k2/build.py` → `run(new=False, upto=None, reset_params=False)`.
Shared helpers: `orc_k2/util.py` (tested in Fusion — read it fully before coding).
Shared parameters + geometry helpers: `orc_k2/params.py` (read-only for module authors).
Hardware facts: `docs/reference_facts.md` and `docs/reference_layout.json` (research output).

## Hard rules
1. Each module file exposes `PARAMS` (list of `(name, value, unit, status, comment)` tuples,
   names unique across the project, prefixed `UNVERIFIED_` unless VERIFIED by an official
   source) and `build(ctx)`. Never edit `util.py`, `params.py`, `build.py` or another module's file.
   If you need a new helper, put it as a private function in your own module.
2. Units: mm, world coordinates, ROS REP-103: +X forward, +Y left, +Z up, origin = ground
   point under the robot centre (base_footprint). Every occurrence has an identity transform
   (util.add_component guarantees it) — so model geometry directly at its final world position.
3. Read dimensions from `ctx.v[name]` (values in mm, read back from Fusion User Parameters),
   never from `params.V`/defaults directly. Use `params.wheel_center(ctx.v, "FL")` etc.
   Where practical, pass parameter *expressions* (strings) to `util.extrude` distances so the
   feature stays linked to the User Parameter (e.g. plate thickness, wheel width).
4. Never invent official-looking dimensions. Anything not stated by OhStem is a placeholder
   → `UNVERIFIED_*` parameter with a comment saying what to measure. Tag placeholder bodies with
   `util.tag(body, "status", "PRELIMINARY")`, verified-shape ones with `"IMAGE_DERIVED"` etc.
5. Separate bodies per physical part; never one body for the whole car; no meshes.
6. Create components only via `ctx.add(parent_occ_or_None, name)` (registers `ctx.occ[name]`).
7. Joints: `util.rigid(a, b, name)` and `util.revolute(moving, fixed, origin_mm, "X"|"Y"|"Z", name)`
   (as-built joints; nothing moves). Note Fusion stores a joint in the lowest common parent
   component, so validation reads `root.allAsBuiltJoints`.
8. No try/except that hides failures. No file IO except what is specified. No UI dialogs.
9. Fusion's API is huge: when unsure of a signature, the Fusion MCP `fusion_mcp_read` tool with
   `queryType: "apiDocumentation"` is available to you ONLY if your role says so. Module authors
   must NOT run scripts in Fusion (another agent integrates); write code carefully instead.

## Component tree (exact names)
```
01_Chassis            [chassis.py]   Beam_X_Main_Plate, Mounting_Holes, Fasteners
02_Motor_Assemblies   [drive.py]     Motor_FL, Motor_FR, Motor_RL, Motor_RR, Motor_Mounts, Shaft_Couplers
03_Mecanum_Wheels     [drive.py]     Wheel_FL, Wheel_FR, Wheel_RL, Wheel_RR
04_Electronics        [electronics.py] ORC_Control_Hub, Hub_Connectors, Hub_Mounting_Standoffs, Battery_2S, Battery_Holder
05_Wiring             [wiring.py]    Motor_Cables, Encoder_Cables, Battery_Cable, Grove_Port_References
06_Reference_Geometry [reference.py] Robot_Coordinate_Frame, Wheel_Axes, Mounting_Reference_Planes
```
Build order is the table order; a later module may use `ctx.occ[...]`, `ctx.anchors` and
`ctx.keepouts` registered by an earlier one.

## Cross-module anchors (name → registering module) — `ctx.anchor(name, p, dir, note)`
chassis: `PLATE_TOP_CENTER`, `MOTOR_BOLT_<corner>_<i>` (bolt hole centres used by motors),
         `HUB_HOLE_<i>` (i=1..4, plate holes under the hub), `BATTERY_ZONE` (centre)
drive:   `MOTOR_TERM_<corner>` (motor power-lead exit point), `ENCODER_CONN_<corner>` (RL, RR
         only — encoder connector exit), `WHEEL_CENTER_<corner>`
electronics: `HUB_PORT_M1..M4`, `HUB_PORT_E1`, `HUB_PORT_E2`, `HUB_PORT_S1..S4`,
         `HUB_PORT_GROVE_1..8` (with label in note), `HUB_PORT_USBC`, `HUB_PORT_PWR_XH`,
         `HUB_PORT_PWR_T`, `HUB_PORT_DC5521`, `HUB_BTN_BOOT`, `HUB_BTN_RESET`, `IMU_CENTER`,
         `BATTERY_LEAD_EXIT`, `HUB_CENTER_TOP`
`p` = connector mouth centre (mm, world), `dir` = unit vector pointing out of the connector,
along which a plug is inserted/removed.

## Keepouts — `ctx.keepout(name, min_corner, max_corner)` (axis-aligned boxes, mm)
drive: `WHEEL_<corner>` (full wheel swept cylinder bbox + 3 mm), `MOTOR_<corner>`, `SHAFT_<corner>`
electronics: `HUB_BODY`, `USBC_ACCESS` (≥ 35 mm plug + hand clearance in front of USB-C),
         `PWR_ACCESS`, `GROVE_ACCESS`, `BATTERY`
Wiring must route outside every keepout except where a cable terminates at its own connector.

## Corner table (params.CORNERS)
FL M1 plain, FR M2 plain, RL E1 encoder, RR E2 encoder — this port↔corner map is the *user's
project wiring* (docs/hardware/orc-k2-bringup-checklist.md), not an OhStem statement; label it so.
