# LiDAR box + H fork: print and fit review

Reviewed `orc_k2/lidar_mount.py`, `module_lidar_mount.md`, `review_box_v4.md`, `reference_facts.md`, and all four `refs/user_v4/*.png`. Code was read only; no Fusion access. Arithmetic below uses the documented baseline (axis Z=95.507, floor Z=53.107). The V4 images show the intended box/fork concept, not dimensional evidence for the rebuilt parts. **Conditional printability pass; full print blocked on physical fit and hardware selection.**

Parameter names below have the `UNVERIFIED_` prefix. “Proposed” names do not exist yet.

## BLOCKER

1. **Measure the interfaces before releasing a full print.** `_mount_holes()` checks the generated Beam X model against itself; it does not verify the metal chassis. `reference_facts.md` explicitly leaves pitch, diameter, thickness and hole coordinates unknown. Minimum measurements and assignments:

   | Interface | Measure / parameter action |
   | --- | --- |
   | Beam X | Row pitch, column pitch, stagger phase and four actual hole coordinates relative to robot centre. `Hole_Grid_Pitch_X -> measured` (currently 8), `Hole_Grid_Pitch_Y -> measured` (16), `Hole_Grid_Diameter -> measured` (4.5), `Chassis_Thickness -> measured` (2). Confirm rows 9/11, columns +/-2 actually give `(72,+/-32),(88,+/-32)`, with 16 x 64 centre spacing. Also measure plate height, underside nut access and front edge beneath box bolts. X slots cannot correct wrong Y spacing or row phase. |
   | LiDAR | Four bore XY coordinates/diameters, tab top and actual bearing underside, pad OD, lowest connector, rear flange and motor envelope. `Lidar_Mount_Tab_Top_Local_Z -> measured` (-10), `Lidar_Mount_Seat_Local_Z -> measured` (-21.1); confirm the resulting 11.1 mm tab stack is real. Bore coordinates are imported from STEP, not adjustable parameters; a mismatch needs geometry work. Measure turret bottom/optical band and clearance throughout rotation. |
   | TB6612 | PCB L/W/thickness, hole count/coordinates/diameters, underside components, header plus **mated plug** height and wire bend. `TB6612_Board_L/W/H`, `PCB_Thickness`, `Header_H`, `Board_Hole_Pitch`, `Board_Hole_D -> measured`. Defaults assume 25 x 21 PCB and two holes 18 apart on its centreline; a different pattern cannot be fixed with pitch alone. |
   | Service/hardware | Real hub position and plug withdrawal direction; Grove/power neck envelopes; screw head D/H, washer thickness, nut AF/H. Set the corresponding mount parameters to measured hardware. The hood is permitted into `PWR_ACCESS`; physical unplugging is unproven. |

2. **Specify stock screw lengths and model their actual tips.** All current mathematical shanks reach their nuts, but several are custom lengths with zero protrusion allowance. Calculations are under-head lengths; ordinary 2.4 mm nuts only, not taller locking nuts.

   | Joint, quantity | Current stack / modeled length | Implementer action |
   | --- | --- | --- |
   | Chassis M3, 4 | 3 fork + 2 plate + 0.6 washer + 2.4 nut = **8.0** | Baseline M3x10 gives 2 mm protrusion below nut; confirm underside clearance. With recommended 5 mm fork, stack becomes 10: use M3x12. |
   | Fork-to-box M3, 4 | (53.107-47) fork/riser + 0.6 washer + 2.4 nut = **9.107** | M3x10 reaches fully, protrudes 0.893 beyond nut into the continuing clearance bore; tip remains below inner floor 58.307. |
   | Sensor M3, 4 | (85.507-53.107) + 0.6 washer = **33.0** | Nut occupies Z=53.107..55.507; M3x30 does not reach it, M3x32 engages only 1.4 mm. M3x35 reaches fully but projects **2 mm below floor**; check against chassis/fork/keepouts at all four locations, otherwise shorten to ~33.5 mm and clean thread ends. Do not substitute x30. |
   | Lid M3, 4 | 4.8 lid - 2 head - 0.2 recess + 6 pilot = **8.6** | Use M3x8: 5.4 mm engagement, 0.6 mm bottom allowance in 6 mm pilot. M3x10 bottoms 1.4 mm early. No nut/heat insert is used here. |

   Proposed independent parameters: `Lidar_Chassis_Screw_Length -> 12` with 5 mm fork, `Lidar_Fork_Box_Screw_Length -> 10`, `Lidar_Sensor_Screw_Length -> 35` only after projection check, `Lidar_Lid_Screw_Length -> 8`. Keep pilot depth independent of screw length. TB M2.5 model length is 3+1.6=4.6: x4 gives 2.4 mm engagement; x5 extends 0.4 into unpiloted floor. Select x4 after trial. **Do not assume a 2 mm M3 head:** if measured head H=3, set `Lidar_Mount_M3_Head_H -> 3`, `Lidar_Box_Lid -> 5.8` to preserve 2.6 bearing stock; if head D=6, also set `Lidar_Mount_M3_Head_D -> 6`, `Lidar_Box_Lid_Boss_D -> 11.4` (2.5 radial stock). Recheck sensor-head height and removal clearance after substitution.

## SHOULD

3. **Stiffen the fork:** `Lidar_Fork_Thickness: 3 -> 5`; retain rail width 16, overlap 14, crossbar 10. Conservative two-rail beam estimate, 5 N at X=131, clamp X=88, assumed effective E=1500 N/mm²: `I=2*16*3^3/12=72 mm^4`, `delta=5*43^3/(3*1500*72)=1.23 mm`; at 5 mm, I=333.3 and delta=0.27 mm. Slots, clamp slip and PETG creep can worsen this; the real sensor load behind X=88 reduces it. This is a screening load, not a measured mass or strength certification. At baseline, flange top becomes 52 and risers shrink from 3.107 to 1.107; hood still sets height. Rebuild/clearance checks remain necessary. Trial-load the assembled mount and check scan vibration.

4. **Validate printing in these orientations.** Start 0.4 nozzle / 0.2 layers / four perimeters / 30–40% infill, PETG; support off after coupon success. Structural widths below are CAD dimensions, not guaranteed extrusion results.

   | Body | Bed face and geometry check | Support / concern |
   | --- | --- | --- |
   | Base | Exterior floor Z=53.107 down, cavity up; 28.8 high. Wall/dividers 2.4; floor 5.2 minus trap 2.6 = **2.6 roof**. Sensor boss radial stock (10-3.4)/2=3.3; board boss (7-2)/2=2.5. | 45° rear hood, vents and divider roof are plausible unsupported. Eight underside hex traps bridge 5.7/cos30°=**6.58 mm** around through-holes; tune cooling/bridge flow. Flat support area exists, but the rear hood itself starts above the bed. |
   | Lid | Flat underside Z=81.907 down; 4.8 high, recesses up. Recess D=5.5+2*0.2=5.9; bearing 4.8-2-0.2=**2.6**; ear radial stock (11-5.9)/2=**2.55**. | No intended support. Apertures print vertically; inspect thin necks left by tangent reliefs in slicer—boss checks alone do not establish every local ligament >=2 mm. |
   | Fork | Broad flange bottom Z=47 down, risers up. Approximate baseline bed area 2722 mm²; rail/slot side stock (16-3.4)/2=**6.3**; 12 mm slots leave **4 mm** between ends at 16 pitch. | No intended support; brim only if corners lift. Keep flange flat for clamping. |

   Keep `Lidar_Mount_M3_Clearance -> 3.4`, `Lidar_Box_Nut_Trap_AF -> 5.7`, `Nut_Trap_Depth -> 2.6`, `Wall -> 2.4`, `Floor -> 5.2`, `Lid -> 4.8`. Nut allowance is 0.2 across flats and 0.2 depth versus modeled nut; coupon first. Smallest deliberate bores are TB pilots 2.0 and lid pilots 2.5: drill/tap to fit rather than forcing a screw. No heat inserts are modeled; an insert needs its supplier's bore, depth and boss redesign. Bottom-open sensor nuts need temporary retention during assembly; fork only captures its own four nuts. Use tiny adhesive spots outside threads or a controlled assembly jig.

5. **Prove removal and cable service with the box mounted.** Lid has a flat butt joint, no locating skirt: no male/female fit clearance is missing. M3 3.4 holes give only **0.2 radial** alignment allowance. Main opening 39.6-38=1.6 clearance; motor 18.15-16.55=1.6; pad relief 7.15+1.6=8.75. Trial the full upward lid path past turret, cap, pulley and installed sensor washers/heads; lower-height interference checks do not prove removal. Lid screws are outside the main openings, but tool access is still a physical test. Chassis tools have only 17.4 x 8.8 floor windows and can be blocked by the sensor: expect lid/sensor removal for adjustment. Box bolts require access from below.

   Rear necks are **8 x 4**, lid-closed; leads must be laid in, plugs cannot be assumed to pass. `Lidar_Box_Port_W/H -> max(current, measured cable bundle + 1 mm total)`; above 10 mm width requires changing the bridge check/roof design, not just the parameter. Add strain relief and a service loop. Grove at the hub may unplug while mounted only if its real withdrawal/tool envelope clears the hood; no connector or hand geometry proves this. Internal TB headers require lid removal. TB header top 70.907 leaves **11 mm to lid underside**, before mated plugs/bends.

6. **Vent the board bay if a loaded temperature trial requires it.** Six vents each have area `8*2 + 8*4/2=32 mm²`, total **192 mm²**, 4 mm webs at 12 pitch. They occupy X=88..120 and do not directly vent the TB bay starting X=138; that bay has only its internal wire passage and open lid reliefs for indirect exchange. Proposed `Lidar_Box_Bay_Vent_X -> 154.5`, one 8-wide, 45° peaked opening in the +Y outer wall, clear of PCB/standoffs; add local geometry rather than shifting all existing vents. No thermal adequacy claim without a trial.

## NICE

7. **Keep the exposure ceiling and protect cable routing.** Printed ceiling 86.707 is **1.5 below turret bottom 88.207**; scan 101.507 is 14.8 above the lid and 28.507 above the nominal 73 mm hub. Thus printed bodies clear the complete turret band by construction if built as specified. Preserve `Lidar_Box_Turret_Gap -> 1.5` minimum. The current wire ceiling 98.507 is above the lower turret band: proposed `Lidar_Wire_Ceiling_Local_Z -> -8.8` for added wiring/plugs near the sensor, so cables also stay below the entire band. Free cables are not included in the ray proof.

8. **Budget, then slice.** From ~139 x 97 floor, 5.2 floor, 2.4 walls, ~29 wall height, lid reliefs and ~10 cm³ baseline fork: estimate base **80–125 g / 4–8 h**, lid **20–40 g / 1–3 h**, fork **10–15 g / 0.5–1.5 h** in PETG at the settings above; total **110–180 g / 5.5–12.5 h**. Assumes density ~1.27 g/cm³ and ordinary desktop speeds; ears/dividers, infill and acceleration make this approximate, not V4 STL volumes. A 5 mm fork adds roughly `2722*2=5444 mm³`, up to **7 g** solid. Slicer mass/time and local section inspection supersede these estimates.

## Ten-minute fit coupon

Aim for ~10 minutes **print time**, then a ten-minute bench trial; confirm in slicer. Use separate small pieces, 0.2 layers, same filament/orientation as production; a full-height enclosure sample cannot fit that budget.

- A 1.2 mm thick, 4 mm wide rectangular gauge frame with four 12 x 3.4 slots at **16 x 64** centre spacing, matching rows 9/11. Put actual screws in all four chassis holes; verify stagger and frame datum, washer seating and underside access. This tests XY only, not fork stiffness.
- A small 5.2-high block with underside **5.7 AF x 2.6 deep** trap, 3.4 through-hole and 2.6 roof; adjacent 5.8 AF option. Add 3.3/3.4/3.5 hole ladder in a thin tab. Check nut insertion/rotation, bridge sag and free M3 sliding. Change trap AF to 5.8 only if 5.7 fails and ligament checks still pass.
- Separate tiny bosses with **2.5 M3 pilot / 6 depth**, **2.0 M2.5 pilot / 3 depth**, and a **5.9 x 2.2** head recess over 2.6 bearing stock. Test actual heads and repeated tightening. A thin two-hole gauge at **18 mm**, D2.8, tests the TB board without printing the bay.
- A rear neck clip **8 x 4** with a flat cap: close around real leads and unplug the hub connector beside a cardboard hood profile. Trace the LiDAR's four measured bores on a paper template first; follow with a thin full-pattern gauge if needed (extra print). Do not claim this small coupon validates all sensor reliefs or lid removal.

Only `docs/print_review.md` was authored for this review. No Fusion build, slicing or physical fit test was performed.
