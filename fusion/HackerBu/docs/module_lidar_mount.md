# Improved V4 concept: LiDAR box + H fork

Owned implementation: `orc_k2/lidar_mount.py`. Source edits are limited to that file and this report. The user's two printable assemblies are retained: the **box (base + lid)** and **H fork**, making exactly three printed bodies. The other robot parts are assembly context. No Fusion connection was used.

```text
07_LiDAR_Mount
  LDS02RR_LiDAR       supplied STEP, parametric yaw then translation
  LiDAR_Box          Box_Base, Box_Lid
  LiDAR_Fork         LiDAR_Fork (one connected body)
  TB6612_Board       PCB/IC/header envelope
  Mount_Fasteners    separate screws, washers and nuts
```

Every occurrence stays at identity and has a rigid as-built joint to `Beam_X_Main_Plate`. `laser` is a robot-aligned Joint Origin inside `LiDAR_Box`; rotating the imported model does not rotate this frame. LDS02RR optical height and zero-angle relationship remain **UNVERIFIED** and must be configured in the driver/TF after measurement.

## V4 defects and fixes

Read [review_box_v4.md](review_box_v4.md), inspected all four `refs/user_v4/*.png` views, and ran the supplied `stlstat.py` / `slice.py` with `python -I`.

| Measured V4 defect | Improved implementation |
| --- | --- |
| Walls/lid at native +19.7/+24.1 block 360/360 directions at Z=6..18 | Entire printed assembly capped at native **-8.8**, 1.5 below turret bottom -7.3; global Z bound plus three 360-ray BRep tests |
| Lid reaches r=29 while turret radius is 34.85 | Tangent-connected reliefs for circular lobes and the housing webs between them: main radius **39.6**, motor/base radius **18.15**, four mounting-pad reliefs **8.75**; >=1.5 clearance to rotating parts |
| Fork starts 3.7 mm away from box | Fork bearing pads and box underside share exactly the same computed plane; **14 mm overlap**, four M3 through-bolts and 5.7 AF captive nuts |
| Lid/fork downward overhang areas 5130/6720 mm2 in file orientation | Flat-bottom base, lid and fork; 45-degree rear/vent roofs; only short captive-nut roof bridges remain |
| No internal TB6612 bay | Front/left internal compartment, two integral board standoffs, internal motor/control-wire passage; two rear external wire exits |

The enclosure protects the lower base housing, motor and PCB/connectors. Sensor neck and mounting-pad tops emerge through the lid relief openings: the stipulated -8.8 ceiling cannot cover the sensor's static upper housing at native Z=0. The rotating turret remains fully exposed.

## Chosen numbers

All new parameters are **UNVERIFIED**. Imported shape and cylindrical bore coordinates are **MODEL_DERIVED**, not manufacturer-certified dimensions. The full added parameter inventory follows below.

| Item | Default / calculated baseline, mm |
| --- | --- |
| Option A turret axis XY / model yaw | `(75,0)` / 180 degrees; motor faces +X |
| Base-top Z / optical local Z | **95.507 / +6** |
| Scan plane above ground / above 73 mm hub | **101.507 / 28.507** |
| Box floor underside / inner floor | **53.107 / 58.307** |
| Lowest connector / floor clearance | **59.907 / 1.6** |
| Sensor boss bearing seats | **74.407** (native -21.1; measure actual pad underside) |
| Box rim / lid top / turret bottom | **81.907 / 86.707 / 88.207** |
| Box wall / floor / lid thickness | **2.4 / 5.2 / 4.8** |
| M3 clearance / trap AF / trap depth | **3.4 / 5.7 / 2.6**; floor retaining roof is 2.6 thick |
| Main / motor / mounting-pad lid relief radius | **39.6 / 18.15 / 8.75** |
| Main rectangular shell XY, before ears/rear relief | X **33..171.9**, Y **-44.708..51.9** |
| Overall box/lid XY including ears | approximately X **33..179.7**, Y **-49..53.5** |
| Sensor / overall enclosure front overhang past X=112.5 | **32.2 / 67.2** |
| Fork XYZ envelope | X **62..138**, Y **-40..40**, Z **47..53.107** (3 mm flange plus 3.107 mm risers) |
| Fork rails / crossbar / flange | widths **16 / 10**, thickness **3** |
| Chassis slots at existing lattice centres | `(72,+/-32)`, `(88,+/-32)`; overall **12 x 3.4**, nominal X travel +/-4.3 |
| Fork-to-box bolts | `(105,+/-32)`, `(131,+/-32)`; four M3 bolts, 14-long bearing pads |
| TB6612 PCB footprint / header rise | **25 x 21**, PCB 1.6, components up to 4, headers 8 above PCB top |
| TB6612 position / envelope top | centre `(154.5,36.5)`, board underside **61.307**, header top **70.907** |
| TB6612 compartment dividers | rear X **138..140.4**, lower Y **21.5..23.9**, integral with base |

These are **host calculations**, not Fusion execution results. The earlier open frame reached ~94.1. A real enclosure and fork first impose this structural lower bound:

`47 plate top + 3 fork + 5.2 floor + 1.6 cavity clearance + 35.6 sensor depth = 92.4 base Z`.

Actual STL inspection then found the rear R38 flange reaches native **-15.8**, below the -10 tab top. Clearance to the rear hood's 45-degree inner wall is measured along its normal. With the current 73.05 mm hub-body envelope, the limiting bound is:

`(73.05+1.5) + (35+1.5) + sqrt(2)*(2.4+1.6) - (75-38) - (-15.8) = 95.507 base Z`, then `+6 = 101.507 scan Z`.

This higher result preserves X=75, actual shell clearance and normal wall thickness. The code selects the lowest height satisfying both bounds, existing geometry below the sensor/floor and >=15 above the hub. A high actual front cable may raise it. Existing cable face bounding boxes are used for the floor check so a remote high connector does not lift the enclosure merely because its entire curved cable has a broad bounding box. No real obstacle is silently ignored to force a 94 mm result.

A straight rectangular rear wall at X~33 would hit the hub. The box therefore has a **45-degree relieved rear hood**, with 1.5 mm actual hub-body clearance and a correctly offset inner slope retaining 2.4 mm normal wall thickness. The fork respects **all named keepouts +3 mm**. The hood can enter the conservative `PWR_ACCESS` hand/plug envelope; inspect actual hub power access in Fusion. This is explicitly reported at build time rather than counted as fork clearance. The larger front overhang houses the TB6612 inside the enclosure instead of the earlier side box; verify front obstacle clearance and cantilever stiffness on the robot.

The STEP has four bores. Their transformed XY centres are approximately `(122,-27.1805)`, `(119,28.5052)`, `(54.5,38.6499)`, `(50.5,-33.5582)`. All are re-probed, supported by integral bosses, and screwed into trapped M3 nuts. The chassis slot centres are verified against actual generated cylindrical lattice faces; no new chassis holes are cut. Open floor access windows **17.4 x 8.8** clear the chassis bolt heads/washer travel and allow adjustment before installing the sensor; later tuning may require lifting the sensor as well as the lid. Nuts must be inserted before attaching the fork. The circular bound on the smallest nut-trap ligament is ~3.63 mm.

## Printing and geometry checks

| Printed body | Bed face / orientation | Predicted >45-degree downward area above bed |
| --- | --- | --- |
| `Box_Base` | Flat exterior floor at world Z=53.107; cavity and bosses upward | **152.46 mm2**, from eight hex-trap retaining roofs; longest bridge **6.58 mm** |
| `Box_Lid` | Flat underside at Z=81.907 on bed; head counterbores upward | **0 mm2** |
| `LiDAR_Fork` | Broad bottom flange at Z=47 on bed; any integral risers upward | **0 mm2** |

These areas are analytic predictions from the designed features. On a successful Fusion build, each BRep is tessellated through `meshManager.createMeshCalculator` at 0.05 mm tolerance and the actual downward/bed/surface areas and connected downward-roof spans are written into the results below and body attributes. A connected roof patch whose shorter XY span exceeds 10 mm fails validation. The algorithm is equivalent to the supplied STL statistic, with a strict >45-degree threshold so intended exact 45-degree slopes are not misclassified by a rounded cosine threshold. The fork's analytic flat bed area is approximately **2722.4 mm2**. The V4 baselines were 156 / 5130 / 6720 mm2 downward area for base / top / fork.

The only horizontal roof spans are the 6.58 mm hex traps and 8 mm cable-neck openings; no unsupported >45-degree span over 10 mm is designed. Rear hood, side vents and internal wire passage have 45-degree roofs. Recessed lid heads retain 2.6 mm bearing thickness; their 11 mm bosses retain at least 2.4 mm radial material. Sensor bosses are 10 mm OD and board bosses 7 mm OD. PETG is the preliminary material; PLA is suitable for fit checks away from heat. Start with four perimeters and 0.2 mm layers, then test the actual cantilever with the sensor installed. Printed strength is not certified by surface-area checks.

Runtime validation retains exact Fusion interference tests against the original robot, between sensor and enclosure/fork/board/fasteners, and between the printed bodies and board. Intended bearing faces may coincide. Tapped screw/pilot overlap is excluded because threads are omitted. It checks every non-LiDAR solid within XY radius 300 against the scan plane and additionally evaluates **360 rays at each of three heights**: baseline Z **89.507, 101.107, 112.707** (native -6, +5.6, +17.2). Rays start at r=34.9 and end at 300, at <=0.5 mm radial spacing, using `BRepBody.pointContainment`; unknown results fail. BBox culling may remove all candidates when every other body is already below a band height. The separate global printed-Z bound proves continuous 360-degree printed-part exposure; the sampled ray test also checks the robot context.

## Wiring, anchors and integration

The motor lead stays inside the enclosure and passes through a peaked internal divider opening to the TB6612. Grove D5/D6 and separate VM/VCC power exit toward **robot -X**, through two open-top neck notches in the rear hood. Lay the cables in before fitting the lid; these are not claims that full connectors pass through an 8x4 opening. Baseline rear exit centres are Z=79.907; route complete wire/strain-relief envelopes below the scan plane, above the hub where necessary. The regulator and power bank remain external and need their own mounting.

Current hardware note controls wiring: D5/GPIO8 -> PWMA, LiDAR TX -> D6/GPIO9, Grove red insulated, common ground. External USB 5 V supplies VM/LiDAR, and a separate regulator supplies TB6612 VCC/STBY/AIN1 at 3.3 V. The older SVG's D3/D4 assignment is superseded.

Anchors: `LIDAR_SCAN_CENTER`, `TB6612_GROVE_IN`, `TB6612_VM_VCC_IN`, internal `LIDAR_MOTOR_LEAD`, `LIDAR_MOUNT_HOLE_1..4`, `LIDAR_TAB_HOLE_1..4`, `LIDAR_WIRE_CEILING`. The `laser` Joint Origin remains robot-aligned. Sensor and enclosure keepouts are registered; the H fork's open centre is not mislabeled as a solid bbox.

Assembly sequence: insert captive nuts, secure the fork to the chassis, attach the empty box from below at its four overlapping pads, install the board and sensor, route leads, then fit the lid. Tune the chassis slots before the sensor obstructs tool access.

Before integration, reset/update **this module's parameters only**, particularly the changed chassis rows **9/11**, Y pitch multiplier **2**, 131 mm fork bolt row and new box/fork defaults. Old user parameters are not overwritten by merely ensuring missing ones. Register stage 07 and its parameter list in the integrator-owned runner if needed; no other module was edited. Rebuild fully after any parameter change: geometry sampling and the computed Z offset refresh on rebuild while the sensor yaw/translation Moves remain parametric.

Measure actual tab bearing faces and holes; optical height/window/zero angle; motor/base outline; real breakout dimensions, headers and mounting holes; chassis pitch and plate height; cable necks and plug/hand access near the rear hood; screw lengths, nuts, washer heads and printer fit. Check front overhang, fork stiffness, lid removal, cable service and cooling in Fusion. Model shank lengths are calculated grips, not stock screw BOM selections. Source STEP geometry and assumed breakout holes must be checked against the physical devices.

Host checks passed: required AST syntax check; authentic generated front lattice membership; enclosure/hood height math; fork overlap and nut-trap ligament checks; triangle-area and connected-roof tests; 3x360 ray logic with obstruction/unknown-state negative tests; parameter/helper checks. In the actual supplied sensor STL, **14,925** sampled cross-section boundary points at nine heights (native -15.2..-7.2), plus eight 1.5 mm XY offsets each, fit the tangent-connected lid reliefs. **9,559** lower sensor vertex/centroid samples, each with 26 spatial offsets at 1.5 mm, clear the analytic lower shell, rear hood, lid bosses and TB divider walls (intended sensor bearing bosses excluded). These finite STL tests support the geometry choices; they do not replace Fusion BRep checks.

Running the permitted STL helper generated `refs/user_v4/__pycache__/stlstat.cpython-312.pyc`. Automatic approval review blocked optional cache cleanup with a policy rejection; no other source files were edited.

<!-- HOST_VALIDATION -->

<!-- PARAMETER_INVENTORY -->

<details>
<summary>Added User Parameters (all UNVERIFIED)</summary>

| Parameter | Default |
| --- | --- |
| `UNVERIFIED_Lidar_Axis_X` | 75 mm |
| `UNVERIFIED_Lidar_Axis_Y` | 0 mm |
| `UNVERIFIED_Lidar_Axis_Z` | 0 mm |
| `UNVERIFIED_Lidar_Yaw_Deg` | 180 deg |
| `UNVERIFIED_Lidar_Scan_Plane_Local_Z` | 6 mm |
| `UNVERIFIED_Lidar_Scan_Clearance` | 15 mm |
| `UNVERIFIED_Lidar_Underside_Clearance` | 5 mm |
| `UNVERIFIED_Lidar_Mount_Clearance` | 3 mm |
| `UNVERIFIED_Lidar_Mount_First_Row` | 9 |
| `UNVERIFIED_Lidar_Mount_Last_Row` | 11 |
| `UNVERIFIED_Lidar_Mount_Column_Pitches` | 2 |
| `UNVERIFIED_Lidar_Mount_Tab_Top_Local_Z` | -10 mm |
| `UNVERIFIED_Lidar_Mount_Seat_Local_Z` | -21.1 mm |
| `UNVERIFIED_Lidar_Mount_Seat_Diameter` | 10 mm |
| `UNVERIFIED_Lidar_Mount_M3_Clearance` | 3.4 mm |
| `UNVERIFIED_Lidar_Mount_M3_Pilot` | 2.5 mm |
| `UNVERIFIED_Lidar_Mount_M3_Head_D` | 5.5 mm |
| `UNVERIFIED_Lidar_Mount_M3_Head_H` | 2 mm |
| `UNVERIFIED_Lidar_Mount_Nut_AF` | 5.5 mm |
| `UNVERIFIED_Lidar_Mount_Nut_H` | 2.4 mm |
| `UNVERIFIED_Lidar_Mount_Washer_D` | 8 mm |
| `UNVERIFIED_Lidar_Mount_Washer_H` | 0.6 mm |
| `UNVERIFIED_Lidar_Box_Clearance` | 1.6 mm |
| `UNVERIFIED_Lidar_Box_Robot_Clearance` | 1.5 mm |
| `UNVERIFIED_Lidar_Box_Rear_Housing_Local_Bottom` | -15.8 mm |
| `UNVERIFIED_Lidar_Box_Rear_Flange_R` | 38 mm |
| `UNVERIFIED_Lidar_Box_Wall` | 2.4 mm |
| `UNVERIFIED_Lidar_Box_Floor` | 5.2 mm |
| `UNVERIFIED_Lidar_Box_Lid` | 4.8 mm |
| `UNVERIFIED_Lidar_Box_Turret_Gap` | 1.5 mm |
| `UNVERIFIED_Lidar_Box_Main_Opening_R` | 39.6 mm |
| `UNVERIFIED_Lidar_Box_Motor_Opening_R` | 18.15 mm |
| `UNVERIFIED_Lidar_Box_Pad_Outer_R` | 7.15 mm |
| `UNVERIFIED_Lidar_Box_Nut_Trap_AF` | 5.7 mm |
| `UNVERIFIED_Lidar_Box_Nut_Trap_Depth` | 2.6 mm |
| `UNVERIFIED_Lidar_Box_Lid_Boss_D` | 11 mm |
| `UNVERIFIED_Lidar_Box_Lid_Recess_Clearance` | 0.2 mm |
| `UNVERIFIED_Lidar_Box_Lid_Engagement` | 6 mm |
| `UNVERIFIED_Lidar_Box_Rear_Lid_X` | 40 mm |
| `UNVERIFIED_Lidar_Box_Rear_Lid_Y_Neg` | -43.5 mm |
| `UNVERIFIED_Lidar_Box_Rear_Lid_Y_Pos` | 48 mm |
| `UNVERIFIED_Lidar_Box_Front_Lid_X` | 174.2 mm |
| `UNVERIFIED_Lidar_Box_Front_Lid_Y_Neg` | -39 mm |
| `UNVERIFIED_Lidar_Box_Front_Lid_Y_Pos` | 47 mm |
| `UNVERIFIED_Lidar_Box_Port_W` | 8 mm |
| `UNVERIFIED_Lidar_Box_Port_H` | 4 mm |
| `UNVERIFIED_Lidar_Box_Grove_Y` | -18 mm |
| `UNVERIFIED_Lidar_Box_Power_Y` | 16 mm |
| `UNVERIFIED_Lidar_Box_Vent_W` | 8 mm |
| `UNVERIFIED_Lidar_Box_Vent_H` | 2 mm |
| `UNVERIFIED_Lidar_Box_Vent_Pitch` | 12 mm |
| `UNVERIFIED_Lidar_Box_Vent_First_X` | 92 mm |
| `UNVERIFIED_Lidar_Box_Vent_Floor_Gap` | 2 mm |
| `UNVERIFIED_Lidar_Fork_Thickness` | 3 mm |
| `UNVERIFIED_Lidar_Fork_Rise` | 0 mm |
| `UNVERIFIED_Lidar_Fork_Rail_Width` | 16 mm |
| `UNVERIFIED_Lidar_Fork_Cross_Width` | 10 mm |
| `UNVERIFIED_Lidar_Fork_Rear_Margin` | 10 mm |
| `UNVERIFIED_Lidar_Fork_Overlap` | 14 mm |
| `UNVERIFIED_Lidar_Fork_Box_Bolt_X_1` | 105 mm |
| `UNVERIFIED_Lidar_Fork_Box_Bolt_X_2` | 131 mm |
| `UNVERIFIED_Lidar_Fork_Slot_Length` | 12 mm |
| `UNVERIFIED_Lidar_Fork_Access_Gap` | 0.4 mm |
| `UNVERIFIED_TB6612_Board_L` | 25 mm |
| `UNVERIFIED_TB6612_Board_W` | 21 mm |
| `UNVERIFIED_TB6612_Board_H` | 4 mm |
| `UNVERIFIED_TB6612_PCB_Thickness` | 1.6 mm |
| `UNVERIFIED_TB6612_Header_H` | 8 mm |
| `UNVERIFIED_TB6612_Header_W` | 2.5 mm |
| `UNVERIFIED_TB6612_IC_L` | 6 mm |
| `UNVERIFIED_TB6612_IC_W` | 6 mm |
| `UNVERIFIED_TB6612_Screw_Head_D` | 4.5 mm |
| `UNVERIFIED_TB6612_Screw_Head_H` | 1.7 mm |
| `UNVERIFIED_TB6612_Board_X` | 154.5 mm |
| `UNVERIFIED_TB6612_Board_Y` | 36.5 mm |
| `UNVERIFIED_TB6612_Board_Clearance` | 2.5 mm |
| `UNVERIFIED_TB6612_Standoff_H` | 3 mm |
| `UNVERIFIED_TB6612_Standoff_D` | 7 mm |
| `UNVERIFIED_TB6612_Board_Hole_Pitch` | 18 mm |
| `UNVERIFIED_TB6612_Board_Hole_D` | 2.8 mm |
| `UNVERIFIED_TB6612_Board_Pilot` | 2 mm |
| `UNVERIFIED_TB6612_Bay_Rear_X` | 138 mm |
| `UNVERIFIED_TB6612_Bay_Inner_Y` | 21.5 mm |
| `UNVERIFIED_Lidar_Check_Ray_Step` | 0.5 mm |
| `UNVERIFIED_Lidar_Check_Window_Margin` | 1.3 mm |
| `UNVERIFIED_Lidar_Check_Mesh_Tolerance` | 0.05 mm |

Each Fusion User Parameter carries its measurement/comment text.

</details>

<!-- FUSION_BUILD_RESULTS -->

Fusion build results (modeled geometry):

```text
{'scan_ground_mm': 101.50685424949238, 'scan_above_hub_mm': 28.506854249492378, 'base_top_z_mm': 95.50685424949238, 'printed_ceiling_mm': 86.70685424949238, 'box_floor_mm': 53.10685424949247, 'worst_non_lidar': 'Mount_Fasteners/Sensor_M3x35_1', 'worst_z_mm': 88.1068542, 'scan_margin_mm': 13.400000049492377, 'exact_robot_pairs': 32, 'exact_internal_pairs': 1, 'exact_sensor_pairs': 16, 'ray_checks': [{'z_mm': 89.50685424949238, 'blocked_directions': 0, 'rays': 360, 'candidates': 0}, {'z_mm': 101.10685424949237, 'blocked_directions': 0, 'rays': 360, 'candidates': 0}, {'z_mm': 112.70685424949238, 'blocked_directions': 0, 'rays': 360, 'candidates': 0}], 'point_containment_calls': 0, 'print_metrics': {'Box_Base': {'surface_mm2': 57355.71905779143, 'bed_mm2': 12525.486321742983, 'downward_over_45_mm2': 392.75424252959306, 'downward_patch_count': 20, 'max_downward_patch_short_span_mm': 5.7000017166137695, 'print_up': [0, 0, 1], 'bed_level_mm': 53.10685634613037}, 'Box_Lid': {'surface_mm2': 15957.634650373479, 'bed_mm2': 5844.497642763376, 'downward_over_45_mm2': 0.0, 'downward_patch_count': 0, 'max_downward_patch_short_span_mm': 0, 'print_up': [0, 0, 1], 'bed_level_mm': 81.90685272216797}, 'LiDAR_Fork': {'surface_mm2': 17677.26560837299, 'bed_mm2': 4943.392422314461, 'downward_over_45_mm2': 1119.8655669782852, 'downward_patch_count': 2, 'max_downward_patch_short_span_mm': 10.0, 'print_up': [0, 0, 1], 'bed_level_mm': 46.99999809265137}}, 'known_bridge_span_mm': 6.581793068761734, 'limiting_height': '45-degree rear hood with normal-thickness wall', 'sensor_front_overhang_mm': 32.150000000000006, 'enclosure_front_overhang_mm': 67.19999999999999, 'chassis_holes_xy': [(88.0, -48.00000000000001), (72.0, -48.00000000000001), (56.0, -48.00000000000001), (88.0, 48.00000000000001), (72.0, 48.00000000000001), (56.0, 48.00000000000001)], 'box_bolts_xy': [(105.0, -32.0), (105.0, 32.0), (131.0, -32.0), (131.0, 32.0)], 'access_window_mm': (17.400000000000006, 8.8)}
```
