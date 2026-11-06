# ORC K2 base-car reference facts

Researched 2026-10-29. Scope: Beam X base with older blue/black motors. No Fusion access or model changes. All writes are under `refs/` and `docs/`.

**VERIFIED** = official text or readable annotation. **IMAGE-DERIVED** = visible shape/layout/count, never a measured dimension. **UNKNOWN** = not established. A photo-derived count does not verify any millimetre geometry. JSON `null` means unknown.

**Axes:** top view has front at page top. Hub device edges use upright CONTROL HUB lettering and motor ports at top; these are not assigned to robot edges.

## Sources and access

All four requested official pages and additional motor/wheel/battery pages were fetched and read. The web reader could not open the hub product page, but direct HTTPS fetched it successfully. Windows curl failed with Schannel SEC_E_NO_CREDENTIALS; Invoke-WebRequest failed on receive. Python HTTPS fallback downloaded the images as data only. No downloaded content was executed. Verified absolute image URLs and local filenames are in [the image manifest](../refs/image_manifest.json). The online assembly app returned a loading shell; its internal guide could not be inspected. No official host was wholly unreachable.

- [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/)
- [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update)
- [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update)
- [hub](https://ohstem.vn/san-pham/orc-control-hub/)
- [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/)
- [plain](https://ohstem.vn/san-pham/dong-co-giam-toc-6v-xanh-truc-kim-loai/)
- [yellow](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v/)
- [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/)
- [battery](https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/)
- [upgrade](https://shop.ohstem.vn/san-pham/dong-co-oh-ga25-370-6v-250rpm-encoder/)
- [app](https://app.ohstem.vn/#!/aib/view/cloud/a68ua8d4/)

## Findings

### a. Beam X chassis

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| quantity | 1 | VERIFIED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |
| catalog_size_mm | [225, 160] Official text is 22.5 cm x 16 cm; not a flat-pattern drawing. | VERIFIED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |
| length_axis | 225 is the long fore-aft axis; 160 is the shorter transverse axis in the depicted assembly Axis assignment is image-derived; the numeric size is separately VERIFIED. Bent/flat extent convention is unspecified. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-6-1.png](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-6-1.png) |
| outline | Broad front and rear crosspieces joined by a narrower waist: deep opposed side recesses with sloping shoulders; broad shallow central recess in each end edge leaves four outward corner ears. X-like outline, not a large X-shaped through-hole. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg), [beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg](../refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg) |
| construction | Planar perforated web with four bent roughly right-angle downturned side flanges, one beside each wheel; bends stop at waist cut-outs. Not a purely flat plate. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg](../refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg) |
| colour | Black/dark grey finish | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg](../refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg) |
| material_grade_and_thickness_mm | Unknown Metal-sheet appearance; alloy, steel versus aluminium, coating specification, thickness and bend radii not stated. | UNKNOWN | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg](../refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg) |
| web_holes | Small round perforations; one large central round aperture; six rounded slots around it (two longitudinal and four diagonal); four transverse obround slots, one in each end ear. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |
| grid | Regular staggered round-hole lattice: alternate rows offset by half a column. Each broad end has seven fully populated rows alternating 10,9,10,9,10,9,10 holes; transition/waist rows are interrupted by outline and central apertures. Counts are read from top image, not a pitch or a complete hole inventory. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |
| flange_holes | Round mounting perforations plus larger shaft-clearance opening and elongated slots; two through-body bolts mount each depicted encoder motor to its side flange. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG), [beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg](../refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg) |
| hole_pitch_diameters_coordinates_mm | Unknown No hole pitch, hole diameter, slot lengths, flange height or exact contour coordinates found. | UNKNOWN | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |

### b-c. Motors and corner assignment

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| kit_population | {"plain_6v": 2, "encoder_6v": 2} | VERIFIED | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update) |
| motor_form_factor | Blue rectangular plastic gearbox with black motor shroud for plain motors; black rectangular plastic gearbox plus longer rear shroud for encoder motors. Offset transverse output shaft; TT/SK11S-style plastic gearmotor family, not cylindrical GA25/JGA25 or N20. Exact manufacturer/model of the black encoder motor not stated. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG), [k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg](../refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg) |
| yellow_tt_variant | Yellow TT plastic gearmotors appear in the older Beam X rendering and discontinued generic 6V motor listing; current assembly illustration uses blue plain and black encoder units. Do not model all four as yellow TT motors. | IMAGE-DERIVED | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-6-1.png](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-6-1.png), [plain-motor-dong-co-dc-giam-toc-6v-1.jpg](../refs/img/plain-motor-dong-co-dc-giam-toc-6v-1.jpg) |
| plain_spec | {"operating_voltage_v": [3, 9], "gear_ratio": "1:90", "no_load_rpm_at_6v": 200, "connector_title": "XH 2.54"} Plain motor title says XH 2.54; hub text says XH 2.0. Physical mating/pitch needs checking. | VERIFIED | [plain](https://ohstem.vn/san-pham/dong-co-giam-toc-6v-xanh-truc-kim-loai/), [k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg](../refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg) |
| encoder_spec | {"recommended_voltage_v": 6, "gear_ratio": "1:48", "encoder": "Hall AB quadrature", "connector_title": "6P 2.0 mm"} | VERIFIED | [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg) |
| encoder_external_appearance | Rear black enclosure behind motor can, with white six-pin socket at the tail. Small internal parts partly visible through side opening; no exposed slotted optical encoder disc is shown. | IMAGE-DERIVED | [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg) |
| encoder_disc_pcb_geometry | Unknown Exact Hall PCB, magnet/disc shape, dimensions and internal location are hidden. | UNKNOWN | [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg) |
| motor_mount | M3 x 25 through-body bolts and locking nuts | VERIFIED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG) |
| motor_mount_side | Motor bodies below web, inside the downturned side flanges; shaft projects outward through flange to wheel. Exploded assembly is inverted, with flanges upward. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |
| shaft_type | Metal output with opposed flats (double-D/flattened shaft appearance), axial hole visible; not an exposed hex shaft. Blue and black motors have similar flat-sided outputs. Confirm actual flat profile, diameter, bore and protrusion with calipers; do not assume GA25 single-D dimensions. | IMAGE-DERIVED | [plain](https://ohstem.vn/san-pham/dong-co-giam-toc-6v-xanh-truc-kim-loai/), [k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg](../refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg) |
| shaft_and_body_dimensions_mm | Unknown | UNKNOWN | [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg), [k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg](../refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg) |
| ga25_upgrade | Official GA25-370 upgrade requires a different brass mecanum coupler when replacing old blue/black K2 motors; its dimensions must not be transferred to this kit. | VERIFIED | [upgrade](https://shop.ohstem.vn/san-pham/dong-co-oh-ga25-370-6v-250rpm-encoder/) |
| official_encoder_corners | ["RL", "RR"] Bottom pair explicitly labelled encoder left/right; top pair labelled left/right plain. Taking diagram top as front agrees with the assembled gripper-front photo. No front arrow is printed. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| official_port_corner_map | Unknown Official diagram establishes motor classes at corners, not M1/M2/E1/E2 wiring. | UNKNOWN | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| project_wiring | {"M1": "FL plain", "M2": "FR plain", "E1": "RL encoder", "E2": "RR encoder"} Known user-project wiring read from canonical local checklist. UNKNOWN applies only to official corroboration of port numbers; motor-class positions agree with official images. Preserve this project map. | UNKNOWN | local checklist: `D:/mecanum-autonomous-robot/docs/hardware/orc-k2-bringup-checklist.md` |

### d. Mecanum wheels

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| quantity | 4 | VERIFIED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG) |
| diameter_mm | 60 | VERIFIED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem-1.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem-1.jpg) |
| roller_count | 9 Nine circumferential roller stations counted around the close-up; verify physically before detailed roller CAD. | IMAGE-DERIVED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem.jpg) |
| roller_angle_deg | Unknown Oblique rollers look approximately 45 degrees, but no exact angle is stated or dimensioned; perspective does not verify 45. | UNKNOWN | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem.jpg) |
| hub_and_colour | Red scalloped wheel side frames, black rollers and black spoked central hub with axial screw hole. Light-coloured roller end bushes visible. | IMAGE-DERIVED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem.jpg) |
| width_mm | Unknown | UNKNOWN | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem.jpg) |
| coupler | Black plastic adapter, broad cylindrical inner collar with flat-sided shaft socket and external hexagonal outer section engaging wheel hub; axial screw retention. Not a flexible shaft coupling. Material plastic is stated in product title; socket exact profile/fit and hex across-flats remain unmeasured. | IMAGE-DERIVED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem-1.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem-1.jpg), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG) |
| coupler_material | Plastic adapters supplied with screws | VERIFIED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem-1.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem-1.jpg) |
| roller_rule | Roller directions must form X when viewed from above | VERIFIED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| roller_slant_top_view.FL | &#92; Front at image top; slash is the visible top roller axis, not roller handedness viewed from outside wheel. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| roller_slant_top_view.FR | / Front at image top; slash is the visible top roller axis, not roller handedness viewed from outside wheel. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| roller_slant_top_view.RL | / Front at image top; slash is the visible top roller axis, not roller handedness viewed from outside wheel. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| roller_slant_top_view.RR | &#92; Front at image top; slash is the visible top roller axis, not roller handedness viewed from outside wheel. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |
| roller_slant_description | FL: upper-left to lower-right; FR: upper-right to lower-left; RL: lower-left to upper-right; RR: lower-right to upper-left. Extending all four directions inward gives X. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapbanhxe1.PNG](../refs/img/assembly-k2-lapbanhxe1.PNG) |

### e. ORC Control Hub

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| controller | ESP32-S3 ORC Control Hub | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/) |
| board_vs_case | Black/dark grey rounded rectangular enclosure with raised central lid, orange/white graphic and exposed recessed peripheral ports; official montage also shows separate controller and motor-driver PCBs. Model the enclosure, not a bare single PCB outline. | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [intro-orc_hub.png](../refs/img/intro-orc_hub.png), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-1-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-1-1.png) |
| mounting_holes | Four round mounting holes near outer corners, approximately rectangular pattern, visible in wiki housing photo. Some older product photos show covered/filled corners. | IMAGE-DERIVED | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc_hub.png](../refs/img/intro-orc_hub.png) |
| dimensions_hole_spacing_mm | Unknown No dimension drawing located. 6x4-min is a Grove-category infographic; 2/3/3 count ports, not dimensions. No mm values appear. | UNKNOWN | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [intro-orc_hub.png](../refs/img/intro-orc_hub.png), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-6x4-min.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-6x4-min.png) |
| plain_motor_ports | {"count": 4, "connector": "XH 2.0 2P"} | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| encoder_motor_ports | {"count": 2, "connector": "PH 2.0 6P"} | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| servo_ports | {"count": 4, "pins_per_port": 3} | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| grove_categories | {"digital": 3, "analog": 2, "i2c": 3} | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-6x4-min.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-6x4-min.png) |
| power_inputs | ["T connector", "XH 2P", "DC 5521"] Official maximum input 12V; no inferred power pin pitch. | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png) |
| grove_printed_labels | ["A0", "A1", "D3/D4", "D5/D6", "D7/D8", "I2C1", "I2C2", "I2C3"] Transcribed legible labels; some earlier photos use I2C2/I2C3 instead of slash notation. D13 and RGB are indicator labels, not extra Grove ports. | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| motor_servo_printed_labels | ["E2", "M4", "M3", "M2", "M1", "E1", "S4", "S3", "S2", "S1"] Left to right along device top edge. | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| buttons | ["BOOT", "RESET"] | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png) |
| power_switch | OFF/ON slide switch on top surface of device right strip, below battery sockets and above green BOOT button | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| imu | Integrated six-axis accelerometer and gyroscope | VERIFIED | [hub](https://ohstem.vn/san-pham/orc-control-hub/) |
| imu_position | Unknown Hidden beneath enclosure; no identifiable physical IMU position in reviewed images. | UNKNOWN | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [intro-orc_hub.png](../refs/img/intro-orc_hub.png) |

### e. Hub edge layout

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| device_top | ["E2", "M4", "M3", "M2", "M1", "E1", "S4", "S3", "S2", "S1"] Ports open upward in recessed top surface; do not assume all insertion vectors horizontal. | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| device_left | ["A0", "A1", "D3/D4", "D5/D6", "D7/D8", "I2C1", "I2C2", "I2C3"] Listed top to bottom; D13 indicator above and RGB indicator below. | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| device_right | ["T power input", "XH 2P power input", "OFF/ON switch", "BOOT"] Listed top to bottom; switch/button on upper face. | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png) |
| device_bottom_sidewall | ["RESET small recessed button at left", "USB-C near centre", "DC 5521 barrel jack toward right"] Left/right stated with CONTROL HUB writing upright, motor edge at top. | IMAGE-DERIVED | [hub](https://ohstem.vn/san-pham/orc-control-hub/), [hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png](../refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png) |
| robot_front | Unknown Device-to-robot rotation not unambiguously established. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |
| robot_left | Unknown | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |

### g. Hub installation

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| position | Hub sits above chassis web near centre/rear, behind the front gripper structure in the Starter photo Gripper is only a front landmark; excluded from base-car CAD. | IMAGE-DERIVED | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |
| front_facing_device_edge | Unknown Foreshortened/obscured photo is insufficient to fix exact case rotation. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |
| standoffs | Unknown Four case holes do not establish four installed standoffs. Type, count, height, screw size and exact chassis holes unknown. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc_hub.png](../refs/img/intro-orc_hub.png), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |

### f. Battery

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| kit_spec | {"series_cells": 2, "listed_voltage_v": 8.4, "capacity_mah": 2500} The illustrations 1.11/1.12 are generic cell/holder/protected-pack examples; not proof of supplied K2 holder. | VERIFIED | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-1.12.png](../refs/img/intro-1.12.png) |
| replacement_listing_conflict | {"listed_capacity_mah": 3000, "listed_voltage_v": 8.4, "text_colour": "green"} Different from 2500mAh kit guide; product photo is blue. Do not silently replace kit specification. | VERIFIED | [battery](https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/), [battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg](../refs/img/battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg) |
| form | Blue shrink-wrapped side-by-side two-cylinder pack with attached leads; not an exposed removable 2x18650 holder in dedicated K2 product photo Exact cell format (18650 or other), BMS and applicability to user 2500mAh pack remain unconfirmed. | IMAGE-DERIVED | [battery](https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/), [battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg](../refs/img/battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg) |
| connectors | Male DC barrel plug plus female barrel charging socket on two leads DC 5521 is supported by hub text, but exact battery plug diameters are not stated. | IMAGE-DERIVED | [battery](https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/), [battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg](../refs/img/battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg) |
| connector_dimensions_mm | Unknown | UNKNOWN | [battery](https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/), [battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg](../refs/img/battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg) |
| mount_position | Unknown No unambiguous base-car battery location shown; cannot establish top/bottom or front/rear. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |
| retention | Unknown Holder, velcro, zip ties, count and orientation not established. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |

### h. Fasteners, couplers and wiring

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| encoder_mount_hardware | {"M3x25_bolts": 4, "locking_nuts": 4, "motors_in_step": 2} Step 1 covers encoder pair, two bolts per motor. | VERIFIED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG) |
| all_four_motor_hardware_total | {"M3x25_bolts": 8, "locking_nuts": 8} Assembly-completion image repeats two body mounts for each plain motor; total inferred from pictured installation, not a published full BOM. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco1.PNG](../refs/img/assembly-k2-lapdongco1.PNG), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG) |
| coupler_quantity | 4 | VERIFIED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG) |
| wheel_screw_sets | {"long_screws": 4, "short_screws": 4} Product photo inventory; sizes, thread and exact allocation not stated. | IMAGE-DERIVED | [wheels](https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/), [wheels-banh-xe-mecanum-60mm-ohstem-1.jpg](../refs/img/wheels-banh-xe-mecanum-60mm-ohstem-1.jpg) |
| encoder_pin_sequence | ["M-", "GND", "A", "B", "VCC", "M+"] Numbered 1..6 as in official pin diagram; connector view matters. | VERIFIED | [encoder](https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-so-do-chan.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-so-do-chan.jpg) |
| base_motor_cables | Two ordinary two-wire motor leads plus two six-wire encoder/motor harnesses, routed to project M1/M2/E1/E2 map Counts follow installed motor population; harness lengths and routing are not verified. | IMAGE-DERIVED | [assembly](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update), [assembly-k2-lapdongco3.PNG](../refs/img/assembly-k2-lapdongco3.PNG), [encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg](../refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg), [k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg](../refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg) |
| cable_lengths_routes_and_other_fasteners | Unknown No reliable base-car full BOM, hub/battery mounting hardware quantities, wire gauge or cut lengths found. | UNKNOWN | [intro](https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update), [intro-orc-k2.PNG](../refs/img/intro-orc-k2.PNG) |

### CAD availability

| Item | Value / description | Status | Evidence |
| --- | --- | --- | --- |
| step_dxf | Unknown No official STEP/STP/DXF/CAD download found on reviewed pages or targeted official-domain searches. Absence from search is not proof none exists. | UNKNOWN | [beam](https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/), [beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg](../refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg) |
| online_assembly | Linked official assembly app exists but fetch exposes only loading shell; actual cloud assembly content unavailable through static fetch App URL is reachable; internal guide is not verified. | UNKNOWN | [app](https://app.ohstem.vn/#!/aib/view/cloud/a68ua8d4/) |

## Practical conclusions and caliper work

Official text verifies the 225 x 160 mm catalogue size, 60 mm wheel size, two plain plus two encoder 6V motors, M3 x 25 motor bolts, hub connector counts/types and 2S 8.4V 2500mAh kit specification. Images establish bent flanges, black/blue motor shapes, the rear encoder pair, X roller layout and the intrinsic hub port arrangement. The local checklist is authoritative for this robot: M1=FL, M2=FR, E1=RL+encoder, E2=RR+encoder. Official images agree on motor classes and are silent on those port assignments.

Before dimensionally faithful CAD, measure:

- Chassis thickness, actual overall envelope and extent convention, flange heights/bends, outline recesses/ears, hole diameters/pitch/coordinates and all slot geometry.
- Motor body and rear-encoder envelope, bolt-hole spacing, shaft centre offsets, shaft flats/bore/protrusion; coupler length, socket profile and hex across-flats.
- Wheel width, hub recess/bore, roller count/angle and roller geometry; wheelbase, track and installed shaft-centre heights.
- Hub enclosure width/length/height, four mounting-hole coordinates/diameters, connector/button offsets and opening sizes; actual installed rotation, spacer type/height/count. Locate IMU from board documentation or direct inspection.
- Actual 2500mAh battery envelope, label and cell/pack form, plug dimensions, mount position/retention; cable lengths, connector pitch compatibility and installed fastener sizes.

Do not infer dimensions from perspective images, treat generic 18650 illustrations as the supplied pack, import GA25 upgrade dimensions into old motors, or interpret the filename 6x4 as a hub size.
