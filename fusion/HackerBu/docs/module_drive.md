# Drive module

Implemented `orc_k2/drive.py` only, plus this handoff. No Fusion connection or
execution was used. Evidence inspected: the official local motor assembly
steps `assembly-k2-lapdongco1.PNG` / `assembly-k2-lapdongco3.PNG`, wheel-layout
step `assembly-k2-lapbanhxe1.PNG`, blue motor product photo ending `-4.jpg`,
black encoder motor photos ending `-3.jpg` / `-5.jpg`, wheel close-up
`wheels-banh-xe-mecanum-60mm-ohstem.jpg`, and wheel/adapter inventory ending
`ohstem-1.jpg`, as cited by `reference_facts.md` / `reference_layout.json`.

## Parts and assembly

- `02_Motor_Assemblies`: four `Motor_<corner>` children, `Motor_Mounts`, and
  `Shaft_Couplers`. Each motor has separate plastic gearbox, silver can,
  hollow black shroud, opposed-flat metal output shaft with axial bore, and
  two brass terminal tabs. FL/FR gearboxes are blue; RL/RR are black.
- RL/RR additionally have a hollow black encoder enclosure, hidden green Hall
  PCB and solid magnet/disc placeholders, white hollow six-pin socket, and
  six contacts. No exposed slotted optical encoder is invented. Concealed
  internals and tail-facing socket orientation require inspection.
- Motor bodies are 65 mm long along X, directed toward the waist from their
  outer gearbox ends. The default 22 x 19 mm cross-section spans Y/Z. Gearbox,
  shroud, and encoder tops are flush with the web underside at Z=45. Shafts
  are exactly coaxial with `params.wheel_center`, Z=30, pointing +Y on the
  left and -Y on the right. The offset from gearbox top is explicitly 15 mm.
- Horizontal gearbox bores use **`MOTOR_BOLT_AXIS_<corner>_1..2`**. The
  `MOTOR_BOLT_*` anchors are top projections and are not used as drilling
  axes. Gearbox outward faces use `MOTOR_FLANGE_INBOARD_*`, default |Y|=78.
  Motor bounds including tabs/socket are FL/FR X=28..95 and RL/RR
  X=-95..-14; |Y|=56..78 and Z=26..45. They clear the shared battery zone,
  all wheels and one another in the default layout.
- **Provisional nut pockets:** the shared body width is 22 mm while chassis
  hardware assumes an 18 mm grip. Inboard circular reliefs leave that grip
  and clear the existing nuts at |Y|=56..60. These reliefs are an explicit
  unverified accommodation, not a detail established by the photographs.
  Confirm actual gearbox thickness/bolt seating and revise before fabrication.
- No separate motor brackets are shown in the research. `Motor_Mounts` has
  an annotated reference sketch and no bodies. Motor occurrences have the
  requested `J_Motor_<corner>_Fixed` rigid joints to `Beam_X_Main_Plate`.
- Each `Coupler_<corner>` under `Shaft_Couplers` contains one black plastic
  collar/hex body with blind double-D socket and axial retention bore.
  Defaults: shaft runs |Y|=78..98; adapter |Y|=92..104; wheel inner face is
  |Y|=100, with 4 mm hex engagement. Each coupler occurrence is rigid to its
  own wheel. Four independent occurrences avoid locking all wheels together.
- `03_Mecanum_Wheels` has four `Wheel_<corner>` children. Each has a black
  central sleeve with hex recess and screw bore, two red polygonal scalloped
  frames, two black spoke inserts, and nine black barrel rollers with metal
  axles and light end bushes. Rollers/axles/bushes are bodies patterned from
  one top station with `util.circular_pattern` about a world-Y
  `util.axis_line`. Roller spin is omitted; each wheel has the requested
  `J_Wheel_<corner>_Rev` revolute joint to its motor about Y.

## Parameters and approximation

No new VERIFIED parameters. Reuses shared VERIFIED `Wheel_Diameter=60` and
M3 dimensions, shared UNVERIFIED motor/shaft/coupler sizes, and REPO_PROFILE
wheel width (40), track (240), and wheelbase (170). Chassis grip, flange
anchors and hole-clearance parameters are read without changing that module.

All 49 new parameters are **UNVERIFIED**, with measurement comments in `PARAMS`:

| Prefix | Suffixes |
| --- | --- |
| `UNVERIFIED_Motor_` | `Gearbox_Length`, `Shaft_End_Offset`, `Shaft_Top_Offset`, `Can_Diameter`, `Shroud_Length`, `Shroud_Wall`, `Nut_Relief_Radius` |
| `UNVERIFIED_Drive_` general | `Fit_Clearance`, `Cut_Overrun` |
| `UNVERIFIED_Drive_Shaft_` | `Length`, `Across_Flats`, `Axial_Bore`, `Bore_Depth` |
| `UNVERIFIED_Drive_Coupler_` | `Diameter`, `Hex_AF`, `Hex_Length`, `Engagement`, `Socket_Depth` |
| `UNVERIFIED_Drive_Terminal_` | `Length`, `Width`, `Thickness`, `Pitch` |
| `UNVERIFIED_Drive_Encoder_` | `Length`, `Wall`, `PCB_Thickness`, `Disc_Diameter`, `Disc_Thickness`, `Connector_Length`, `Connector_Width`, `Connector_Height`, `Connector_Wall`, `Pin_Pitch` |
| `UNVERIFIED_` roller control | `Roller_Count` (9 photo-counted), `Roller_Angle` (45 deg nominal) |
| `UNVERIFIED_Drive_Roller_` | `Length`, `Radius`, `Axle_Diameter`, `Bush_Diameter`, `Bush_Length`, `End_Clearance` |
| `UNVERIFIED_Drive_Rim_` | `Thickness`, `Inner_Radius`, `Base_Radius`, `Tip_Clearance` |
| `UNVERIFIED_Drive_` axle seat | `Axle_Seat_Engagement` |
| `UNVERIFIED_Drive_Hub_` | `Radius`, `Insert_Thickness`, `Spoke_Count`, `Screw_Diameter` |

The roller is an **arc-revolved barrel**, not a cylinder. With wheel radius R,
roller axis radius rc=R-middle_radius, and axial coordinate t, the meridian is
`rho(t)=sqrt(R*R-t*t)-rc`. This conservative construction keeps the entire
barrel within radius R and reaches R at its top middle. Its arc diameter is
dimensioned with the actual Fusion expression `Wheel_Diameter`. Default
rubber length is 32 mm and middle radius is 6 mm. It is a convenient editable
approximation, not a measured contact profile. Nine discrete stations leave
about 0.74 mm static rubber-to-ground gap in the mandated top-seed pose;
nominal swept radius/keepout remains 30 mm. Check contact profile and phase
in Fusion before treating this as a contact/traction model.

Side frame outer faces span the 40 mm width; default frame thickness 3.5 mm
leaves at least 4.21 mm axial rubber clearance. Small axle seat penetration
is nominal 0.1 mm; detailed bearing/seat holes and moulded fillets are omitted.
Rubber bore/axle radial clearance is 0.15 mm. Scallop lobes are phased to the
inclined axle endpoints independently on the two sides. Spoke window and
concealed PCB positions use simple proportional layouts, not official sizes.

Lengths/positions update on **rebuild**. Some extrusion distances and the
roller arc diameter carry expressions; editing individual parameters without
rebuilding does not update the entire assembly coherently. Fusion angle
values are read as radians even though `UNVERIFIED_Roller_Angle` uses deg.
Preflight rejects an inconsistent plate/shaft offset rather than moving an
axle off the shared wheel centre, and conservatively rejects roller layouts
whose separation cannot be proven.

## Handedness, anchors and keepouts

`ROLLER_HANDEDNESS={FL:+1, FR:-1, RL:-1, RR:+1}`. Top roller axis is
`u=(s*sin(a),cos(a),0)`; all wheel bodies and wheel occurrences have
`roller_handedness` metadata. The seed also records `top_axis_world`.

Verification: select the highest roller and obtain its cylindrical bore axis
(or distinct principal inertia axis), orient it to positive Y, then dot with
`(1,1,0)`. At 45 degrees FL/RR give sqrt(2), FR/RL give 0. Equivalently,
absolute dot with the expected normalized diagonal is 1; FR/RL axes are
parallel to `(1,-1,0)` with the opposite sign. This matches the official X
image with +X forward/up the page and +Y left. Do not infer handedness from
the outside-facing view of just one wheel.

Registers `WHEEL_CENTER_<corner>` (outward +/-Y direction),
`MOTOR_TERM_<corner>` (tailward -sx X), and rear-only
`ENCODER_CONN_RL/RR` (tailward -sx X). Rear power and encoder anchors share
the six-pin socket: motor power uses its M-/M+ contacts, not a second harness.
The M1=FL, M2=FR, E1=RL, E2=RR port table is the user's project wiring map.

Registers `WHEEL_<corner>` as the full nominal swept cylinder bounding box
plus 3 mm in every direction; `MOTOR_<corner>` covers gearbox, can, shroud,
tabs and encoder/socket; `SHAFT_<corner>` covers shaft plus adapter through
the hub engagement. Connector anchors lie at keepout boundary mouths.

## Validation and integrator checks

Passed the requested host AST syntax check, cross-module parameter-name
uniqueness, default geometry/datum preflight, conservative separation of all
patterned rubber barrels, X-handedness checks, and 299,520 sampled roller
surface points within R=30 and clear of side frames. Invalid roller radius,
fractional count, shaft length, shaft top offset, oversized battery and socket
width were rejected. Both shared battery mounting alternatives passed default
clearance. No host fake was committed and no Fusion execution was attempted.

In Fusion check the two-edge meridian planes, arc diameter dimensions,
double-D closed profiles, revolutions, body patterns/appearances, four
independent wheel joints and four coupler rigid joints; verify no unintended
part interference and only nominal axle/frame contact. Inspect bolt/nut pocket
seating, shaft/flange clearance, hex fit, omitted wheel retention screws, motor
can/shroud details, actual wheel contact, and hidden encoder internals against
hardware. The existing chassis supplies only rear motor bolts/nuts; front
fastener completion is an integrator issue outside drive.py ownership.
