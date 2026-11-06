# ORC K2 integration report

Completed 2026-10-29 in Autodesk Fusion through the `fusion` MCP server.
This report supersedes the earlier module handoff descriptions where the integration changes differ.

## Target and safety

Only the design carrying `util.MARK_GROUP` / `util.MARK_NAME` was modified. Its active document is `Untitled`, marked as `ORC_K2_Mecanum_AGV`. Other open documents, including the LiDAR design, were never activated, modified, saved or closed by this integration. No document save/close operation or CAD export was run.

`docs/CONTRACT.md`, `orc_k2/validate.py`, `orc_k2/export.py`, `orc_k2/params.py`, `orc_k2/util.py`, and all shared VERIFIED values were left unchanged. No exceptions were caught or suppressed. No validation checks or roller bodies were removed to obtain a pass.

## Build sequence and final output

Executed the required stages with the supplied import/reload preamble: `01_Chassis`, `02_Motor_Assemblies`, `04_Electronics`, `05_Wiring`, then full builds. The first wiring attempt raised Fusion's `ASM_SELF_INTER` error; the script failure was surfaced and the cable construction was corrected. Interference checks identified 72 missing roller axle seats and the RESET/lid overlap; both were fixed geometrically.

The final full build used `b.run(new=False)` with the owning wiring parameter `UNVERIFIED_Wiring_Upper_Separation = 5 mm`. The module default is also 5 mm. Final output, verbatim:

```text
[build] orc_k2.chassis ok
[build] orc_k2.drive ok
[build] orc_k2.electronics ok
[build] orc_k2.wiring ok
[build] orc_k2.reference ok
[build] done: 34 occurrences, 72 anchors, 17 notes
[integration] keyed wheel assemblies use half-pitch ground-contact pose
```

Build data: [build_summary.json](build_summary.json). Frame data: [frames.json](frames.json).

## Final validation

Ran `val.run(check_interference=True)` through a script with `object.readOnly=true`. Final error and warning arrays, verbatim:

```json
{
  "errors": [],
  "warnings": []
}
```

| Check | Final result |
| --- | --- |
| Solid bodies | 286; no mesh bodies |
| Interferences | `[]` |
| Timeline | 852 items; `timeline_unhealthy: []` |
| Joints | 4 revolute, all along world Y; 14 rigid |
| Plate extent | 225 × 160 × 24 mm, including downturned flanges |
| Parameters | 189 total: 5 VERIFIED, 184 UNVERIFIED-prefixed |
| Frames | `base_footprint`, `base_link`, four wheel frames, `imu_link` present |
| Occurrence transforms | All identity; separately inspected after the final build |
| Wheel ground contact | Every wheel's minimum Z is 0.00 mm to reported precision |

The roller check inspected actual cylindrical bore faces, independently of builder metadata:

| Corner | Rollers | Actual top axis XYZ | Slant | Angle to wheel axis |
| --- | --- | --- | --- | --- |
| FL | 9 | (0.664, 0.707, 0.242) | `\` — expected | 45.0° |
| FR | 9 | (-0.664, 0.707, 0.242) | `/` — expected | 45.0° |
| RL | 9 | (-0.664, 0.707, -0.242) | `/` — expected | 45.0° |
| RR | 9 | (0.664, 0.707, -0.242) | `\` — expected | 45.0° |

The nonzero Z components result from the half-pitch wheel pose; projected roller axes retain the required X arrangement. Nominal wheel diameter remains 60 mm, axle height 30 mm. Discrete stationary wheel bounds are approximately 59.64 mm in X and 59.27 mm in Z; these are pose-dependent bounds, not a change to nominal diameter.

Complete result, including all bodies, parameters, frames, joints and bounds: [validation.json](validation.json).

### Validator API compatibility

The unmodified supplied validation script initially raised:

```text
AttributeError: 'AsBuiltJoint' object has no attribute 'healthState'
```

The installed Fusion API provides that health value on `joint.timelineObject`. Subsequent validation invocations added this runtime compatibility property before calling the unchanged validator:

```python
import adsk.fusion
adsk.fusion.AsBuiltJoint.healthState = property(
    lambda joint: joint.timelineObject.healthState
)
```

This adapter returns the actual timeline health; it does not substitute a passing value, catch an error, or bypass a check. It changes no design geometry and was used with `object.readOnly=true`. A fresh Fusion Python session needs this adapter until the protected validator is updated separately.

## Changes by file

| File | Change and reason |
| --- | --- |
| [chassis.py](../orc_k2/chassis.py) | Completed the front motor hardware, giving two M3×25 bolts and two nuts per motor, eight of each overall. Rear count is officially documented; repetition on front motors is image-derived. Existing clearance bores and gearbox reliefs were retained. |
| [drive.py](../orc_k2/drive.py) | Cut real inclined axle clearance bores through both red wheel side frames, patterned at all nine stations. This removed the 72 axle/frame interferences. `Shaft_Couplers` directly owns the FL adapter; FR/RL/RR adapters remain separate child occurrences with their own wheel joints, satisfying the required solid-bearing component without placing all four adapters in one rigid occurrence. Added a half-pitch assembly pose for odd roller counts, applied equally to wheel bodies, keyed output shafts and couplers. This removed the former 0.73 mm static ground gap while preserving fits, identity occurrence transforms and handedness. |
| [electronics.py](../orc_k2/electronics.py) | Replaced the intersecting deck-mounted RESET cap with a recessed sidewall actuator and an actual clearance opening. Added `UNVERIFIED_Elec_Button_Clearance`. Moved the battery's male barrel plug to the hub jack; the power-pigtail anchor now lies at its actual cable end, and a new anchor locates the back of the inserted plug. Added power-pigtail and charging-branch keepouts so wiring can join its own lead while avoiding the other branch. |
| [wiring.py](../orc_k2/wiring.py) | Replaced unbounded fitted-spline sweeps with connected straight runs and tangent circular elbows. Added adjustable guide lanes, bend target, cable gap, deck clearance, edge offset and low battery-crossing parameters. Reserved other connector corridors and earlier cable envelopes; retained radius-inflated keepout and endpoint checks, and checked rounded paths too. Lowered upper lanes to 5 mm spacing, simplified the rear-right overhead route, preferred vertical service bows, and routed battery continuation between the physical pigtail and inserted plug. This resolved sweep self-intersection and cable crossing risks without disabling keepouts. |
| [reference.py](../orc_k2/reference.py) | Kept the required joint-origin name `imu_link`; retained `imu_link_UNVERIFIED` on its point sketch and attached explicit status/source attributes to the origin. `frames.json` continues to state that position and orientation are unverified. |

Host checks passed for all module syntax, 189 unique parameter names, status prefixes, and all five guided routes against the assembled anchors/keepouts. Fusion then built the actual sweeps and ran the full solid interference analysis.

## Screenshots inspected

All five final 1600 × 1000 PNGs were captured with `fusion_mcp_read`, `queryType="screenshot"`, using the requested directions, and were visually inspected after the ground-contact rebuild. They are direct Fusion screenshots. Construction-reference occurrences and joint glyphs were turned off for clarity; physical solids remain visible. View names are Fusion camera conventions; robot forward remains world +X.

| Direction / image | Visual inspection |
| --- | --- |
| [iso-top-right](screenshots/integration_iso-top-right.png) | Perforated dark Beam X, four downturned flanges, red scalloped wheel frames with black barrel rollers, hub on standoffs above the plate, and separate routed leads. Tall initial cable loops were reduced. |
| [top](screenshots/integration_top.png) | Opposed recesses and corner ears form the Beam X outline. Top roller directions extend inward as an X. Hub and port rows remain visible; cable lanes do not run through the wheels. |
| [front](screenshots/integration_front.png) | Wheel crowns meet the Z=0 grid line. Hub is supported above the plate, motors and blue pack remain below it, and sidewall ports/inserted battery plug are visible. |
| [left](screenshots/integration_left.png) | Under-plate motor and battery heights, spacer gap, and compact upper harness lanes are visible. Wheel rubber reaches ground; the battery cable clears below the motor/flange region. |
| [bottom](screenshots/integration_bottom.png) | Two blue front gearboxes, two black rear encoder assemblies, silver cans, four shaft/coupler connections, central wrapped battery with U strap, and separate charging branch. No solid overlaps or detached major assemblies were visible. |

The visible result resembles the researched ORC K2 base car; gripper hardware and the separate LiDAR document are outside this model.

## Remaining known issues

- This remains a preliminary model with 184 UNVERIFIED-prefixed parameters. Chassis contours, perforations, bends, motor/hub/pack sizes, installed rotation, wheel width/track/base and mounting details need physical measurement. Only five shared mechanical values carry VERIFIED status.
- Gearbox nut reliefs, four hub spacer assemblies and the battery U strap are proposed accommodations. Actual retention, materials, threads, bearing seats and hardware seating require hardware confirmation. Wheel axial retention screw sets are still omitted because their allocation and dimensions are unknown.
- Roller barrels/scallops, hidden Hall internals, button/socket details and lid graphics are approximations. Rollers are fixed bodies within each wheel; roller spin, drive motion and contact dynamics were not simulated.
- Cable bodies represent harness envelopes. Exact conductor branches, contacts, mating plugs for motor/encoder sockets, polarity, connector pitch and production bend limits are not established. The target bend radius and guide lanes need installation review. Static clearance does not establish electrical correctness or clearance during suspension/impact/cable flex.
- `imu_link` is a required reference name, not a measured sensor transform. Its UNVERIFIED status remains in metadata, sketch naming and frame data.
- The validator requires the runtime API compatibility property described above in this installed Fusion version. The protected source was not edited.

No unresolved validator errors, warnings or solid interferences remain in the final static assembly. No CAD exports were created, and neither document was saved or closed.

## Rework 2

Completed 2026-10-29 after reviewing the verifier's Z-up `docs/views/top.png`, `front.png` and `left.png`. This section supersedes the earlier wiring layout, screenshot review and runtime-adapter issue above.

### Wiring changes

Reworked [wiring.py](../orc_k2/wiring.py) only; no chassis openings were invented or enlarged, and no protected source or shared VERIFIED values were changed.

- Added `UNVERIFIED_Wiring_Max_Z_Above_Hub = 8 mm`. `build()` asserts the parameter is at most 8 mm, checks planned paths, and asserts the maximum Z of each actual swept cable solid against the hub-top-plus-parameter ceiling.
- Removed the overhead service bows and diagonal lid crossing. Top connectors now have a **4.400 mm straight vertical departure** and a short outward bend; the bend apex is 8 mm above the connector mouth. Both remain within the requested 10 mm exit limit.
- Port mouths sit inside the case outline, so their local fan-out crosses the peripheral connector strip to reach its edge. This exception is confined to the individual connector's YZ plane and its short outward exit corridor. It does not cross the raised lid. After that exit, the harness stays beside the case or below its underside; it never routes across the hub roof.
- Motor/encoder runs follow low lanes, then descend through the existing Beam X waist cut-outs at **X = +14 mm for plain motors, X = -4 mm for encoders, Y = ±67 mm**. They no longer rise over the outer plate edges. Separate low crossing lanes prevent cable-to-cable intersections.
- The battery lead descends through the waist beside the plate and continues below the plate and motors to the actual power pigtail. Its short hub-plug connection remains at the sidewall.
- Added `UNVERIFIED_Wiring_Plate_Clearance = 1 mm`, `UNVERIFIED_Wiring_Exit_Lane_Y = 42 mm`, and `UNVERIFIED_Wiring_Encoder_Left_Lane_Y = 50 mm`. Clearance below 1 mm is rejected.

All registered hub, motor, wheel, shaft, USB-C, power, Grove, battery and pigtail keepouts remain checked, together with other connector corridors and previously planned cable envelopes. The old private full-rectangle plate proxy incorrectly filled real waist openings; it was replaced with a check against the **actual Beam X BRep solid**. No registered keepout or check was deleted.

The plate check samples at at most 0.25 mm spacing and measures point-to-solid distance where the plate Z bounds cannot already prove clearance. A 0.15 mm allowance covers sample spacing and circular-arc chord error. The certified cable-surface clearance lower bounds, including that allowance, are:

| Harness | Certified Beam X clearance lower bound |
| --- | --- |
| M1 / FL | 1.011 mm |
| M2 / FR | 1.011 mm |
| E1 / RL | 1.154 mm |
| E2 / RR | 1.154 mm |
| Battery | 1.046 mm |

These conservative bounds prove at least 1 mm clearance; they are not manufacturing measurements of the real robot.

### Full rebuild and validation

Ran the supplied import/reload preamble and `b.run(new=False)`. Final output, verbatim:

```text
[build] orc_k2.chassis ok
[build] orc_k2.drive ok
[build] orc_k2.electronics ok
[wiring] max cable Z=78.750 mm; allowed=81.050 mm
[build] orc_k2.wiring ok
[build] orc_k2.reference ok
[build] done: 34 occurrences, 72 anchors, 23 notes
```

Ran the verifier-updated `val.run(check_interference=True)` with `object.readOnly=true`. It now reads joint health from `timelineObject` directly. **No runtime adapter was added or needed for Rework 2.** The earlier compatibility limitation is resolved by that verifier update; the validator was not edited during this rework.

Final errors, warnings and interference result, verbatim:

```json
{
  "errors": [],
  "warnings": [],
  "interference": []
}
```

There are **286 solids, no meshes, 852 healthy timeline items, 4 revolute joints and 14 rigid joints**. All wheel handedness checks and required frames pass. Parameters total 193: 5 VERIFIED and 188 UNVERIFIED-prefixed. Current detailed results are in [validation.json](validation.json), with route/clearance notes in [build_summary.json](build_summary.json).

### Independently measured cable heights

A separate read-only Fusion script measured the final body bounding boxes rather than relying on route waypoints or builder tags:

| Cable solid | Measured maximum Z above ground |
| --- | --- |
| `CBL_M1_to_Motor_FL` | 78.000 mm |
| `CBL_M2_to_Motor_FR` | 78.000 mm |
| `CBL_E1_to_Motor_RL` | 78.750 mm |
| `CBL_E2_to_Motor_RR` | 78.750 mm |
| `CBL_DC5521_to_Battery_2S` | 62.500 mm |

**Measured maximum cable Z: 78.750 mm.** Measured hub top, including the printed film, is **73.050 mm**. Thus the highest cable is **5.700 mm above the hub**, below the asserted **81.050 mm** ceiling by **2.300 mm**. The maximum Z of **all physical solids** is also 78.750 mm, below hub top + 10 mm. A scan plane at Z = 95 mm has **16.250 mm vertical separation** from the highest current solid. No LiDAR tower was added.

### Regenerated Z-up views inspected

Executed `import orc_k2.views as v; v.run()` through the Fusion script entry point. All six 1400 × 1000 images were regenerated and opened for visual inspection:

| View | Inspection |
| --- | --- |
| [top](views/top.png) | Orange/white lid is unobstructed. Short plug fan-outs lead outward; low runs stay beside or beneath the case. No diagonal cable crosses the lid. X roller arrangement remains correct. |
| [front](views/front.png) | Former tall arches are absent. Cable crowns sit only slightly above the lid; the battery's main lead runs below the plate and motors. |
| [left](views/left.png) | Four short top plug exits and downward side runs replace the high overhead loops. Low routes enter the waist openings without crossing metal. |
| [bottom](views/bottom.png) | Existing waist cut-outs carry the motor/encoder descents. Battery continuation remains under the assembly, with the charging branch separate. |
| [iso](views/iso.png) | Short peripheral fan-outs, low plate runs and cut-out descents are visible. No major floating parts, overlaps or cable-on-lid route were visible. |
| [iso_rear](views/iso_rear.png) | Confirms the unobstructed lid and the under-plate battery path from the opposite side. |

Only construction references and joint glyphs were hidden for the views; no physical solids were hidden. The earlier hardware/connector/dimension assumptions still require measurement, and static clearance is not a cable-flex or electrical validation.

Only the ORC_K2-marked design was modified. The open `Lidar` document was not activated or touched. No document was saved or closed, and no CAD export was run.
