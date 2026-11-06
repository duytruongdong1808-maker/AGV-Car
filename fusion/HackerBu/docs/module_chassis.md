# Chassis module

Implemented `orc_k2/chassis.py`: `01_Chassis` with `Beam_X_Main_Plate`,
`Mounting_Holes` (reference sketches only), and `Fasteners`.

The dark Beam X body has broad end crosspieces, a narrow waist with sloping
side recesses, shallow end recesses/four ears, central round aperture, two
longitudinal/four diagonal rounded slots, four transverse ear slots, and a
staggered perforation lattice. Seven broad-end lattice rows alternate 10/9
holes before clipping around proposed technical mounts. Four downturned
flanges are separate join extrudes into the same physical plate body, with
shaft openings, horizontal motor bores, general perforations and end slots.
Sharp flange roots and straight contour shoulders approximate photographed
bends/radii; this is not a sheet-metal flat pattern or manufacturing model.

Evidence inspected: `beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg`,
`beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg`,
`assembly-k2-lapdongco1.PNG`, `assembly-k2-lapdongco3.PNG`.
The assembly illustration is inverted: its upward flanges face down in use.

## Parameters and hole classes

No new VERIFIED parameters. Existing shared VERIFIED `Chassis_Length` (225),
`Chassis_Width` (160), `Motor_Bolt_Length` (25), `Motor_Bolt_Diameter` (3) are
reused. Thickness, ground height, wheelbase/track, hub/battery positions and
hub pitches come from existing shared UNVERIFIED/REPO_PROFILE parameters.

All added parameters are UNVERIFIED, with individual measurement comments:

| Prefix / group | Added parameter suffixes |
| --- | --- |
| `UNVERIFIED_Chassis_` outline | `Waist_Half_Width`, `Waist_Half_Length`, `Shoulder_X`, `End_Recess_Depth`, `End_Recess_Half_Width`, `Ear_Inner_Y`, `Ear_Shoulder_Depth`, `Flange_Depth` |
| `UNVERIFIED_Hole_` web | `Central_Diameter`, `Grid_Diameter`, `Grid_Pitch_X`, `Grid_Pitch_Y`, `Grid_Extent_X`, `Edge_Clearance`, `Centre_Slot_Width`, `Long_Slot_Length`, `Long_Slot_Offset_Y`, `Diagonal_Slot_Length`, `Diagonal_Slot_Centre_X`, `Diagonal_Slot_Centre_Y`, `Ear_Slot_Length`, `Ear_Slot_Width`, `Ear_Slot_End_Inset`, `Ear_Slot_Y` |
| `UNVERIFIED_Hole_` technical | `Hub_Diameter`, `Battery_Diameter`, `Battery_Spacing_X`, `Battery_Spacing_Y`, `Motor_Clearance`, `Motor_First_Inboard_X`, `Motor_Pitch_X`, `Motor_Above_Axle_Z`, `Shaft_Clearance` |
| `UNVERIFIED_Hole_` flange | `Flange_Row_Pitch`, `Flange_Top_Inset`, `Flange_First_X`, `Flange_Last_X`, `Flange_Slot_X`, `Flange_Slot_Length`, `Flange_Slot_Width` |
| `UNVERIFIED_Chassis_` hardware | `Motor_Grip_Y`, `Bolt_Head_Diameter`, `Bolt_Head_Height`, `Nut_Across_Flats`, `Nyloc_Height` |

Technical holes: two horizontal gearbox bolt bores and one shaft aperture per
flange; four proposed hub/standoff web holes; four proposed battery/holder web
holes. Hub/battery mounting and retention are UNKNOWN in the research. These
eight web holes are explicit proposals and may differ from the official
lattice. Technical mounting circles have separate `TECHNICAL_*` reference
sketches. No vertical motor holes are invented in the web.

Decorative/general-purpose holes: staggered web lattice, other flange round
perforations, central aperture/six slots, four ear slots and flange end slots.
These are usable perforations, not an asserted cosmetic purpose. Their
coordinates/dimensions are placeholders, not an exact hole inventory.
The fabrication sketch includes the outline and all web openings in one
profile; construction-circle inspection sketches classify round holes
separately. Lattice circles are omitted near outline/other openings to avoid
intersecting profile loops. Invalid proposed mount intersections raise errors.

## Anchors and drive integration

- `PLATE_TOP_CENTER`: (0,0,plate top), +Z. Datum lies over central aperture.
- `HUB_HOLE_1..4`, `BATTERY_HOLE_1..4`: plate-top centres, -Z. Ordering:
  (-X,-Y), (-X,+Y), (+X,-Y), (+X,+Y). Hub points use shared `hub_center` and
  shared `UNVERIFIED_Hub_Hole_Spacing_X/Y`.
- `BATTERY_ZONE`: shared `battery_center`, including its proposed top/bottom Z.
- `MOTOR_BOLT_<corner>_1..2`: requested plate-top references, -Z; **projections
  only**, not actual vertical bores. Y is the flange thickness midplane.
- `MOTOR_BOLT_AXIS_<corner>_1..2`: **actual** outer-flange bore centres,
  direction (0,-sy,0). Drive must cut horizontal Y bores at these anchors.
- `MOTOR_FLANGE_INBOARD_<corner>`: shaft X, flange inside Y, web underside Z;
  gearbox outboard mating datum. `MOTOR_FLANGE_SHAFT_<corner>`: actual shaft
  aperture centre at outer flange Y and shared wheel axle Z.

No chassis keepouts registered; a full web bounding box would incorrectly
block all central wiring routes. Drive/electronics own their specified
keepouts. Plate occurrence is grounded; Fasteners are rigid-joined to it.

Research shows horizontal through-gearbox bolts, so this overrides the
vertical-fastener alternative. Default flange outer Y is +/-80, inner Y
+/-78; actual bolt Z is 35. Bolt X is wheel-centre X minus sx*(10,24).
Drive must preserve motor top flush with web underside and align its shaft
and bolt bores to these datums. The horizontal 25 mm bolt cannot clamp the
shared 65 mm motor-body length along Y. Proposed clamped gearbox thickness
is a separate 18 mm parameter, ending at |Y|=60; nuts occupy |Y|=56..60;
bolt tip is |Y|=55. Integrator must reconcile the requested motor envelope
with the photographed transverse gearbox mount rather than stretch a bolt.

Exactly four M3x25 bolts/four locking nuts are modeled: two on each rear
encoder motor, matching the explicit role count and the official step-1
inventory. Front flange bores/anchors exist without fasteners. Research
indicates eight for a complete four-motor installation; integrator must
resolve this count before calling the whole car mechanically complete.
Each bolt head joins its shank into one body; each nut is a separate hex
prism with axial bore. AF 5.5 is the nominal ISO M3 size supplied in the brief,
not a measured OhStem nut. Thread/helical geometry and nylon insert detail
are omitted; nut height and head form need measurement.

## Validation / Fusion checks

Host AST syntax check and host geometry checks only; no Fusion connection.
Most coordinates update on **rebuild** after Change Parameters; plate
thickness/start have live expressions. Check that Fusion creates one plate
body (four flange joins), eight fastener bodies and no solids in
Mounting_Holes; inspect profile inner loops and flange normals. Check
grounding and rigid joint, actual bolt/nut contact, motor matching bores,
shaft alignment, wheel/coupler clearance, and battery/hub support/interference.
Confirm catalogue envelope versus bent/flat extent, all contours/bends,
actual perforation layout and all UNVERIFIED dimensions with hardware.
