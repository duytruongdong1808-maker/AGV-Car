# Electronics module report

Implemented `orc_k2/electronics.py`. No shared builder/helper/parameter files were changed. Fusion was not run.

## Geometry and evidence

- Exact required component tree: `04_Electronics` with `ORC_Control_Hub`, `Hub_Connectors`, `Hub_Mounting_Standoffs`, `Battery_2S`, `Battery_Holder`.
- Rounded dark enclosure, separate raised lid, four through holes, simplified orange/white printed films, green BOOT cap, RESET cap and slide switch. Graphic text/logos are omitted. The RESET cap is on the deck as requested; the photographed recessed sidewall actuator is simplified and explicitly tagged.
- Separate connector bodies, with open housing mouths. Device top order is E2, M4, M3, M2, M1, E1, S4, S3, S2, S1. Device left order is A0, A1, D3/D4, D5/D6, D7/D8, I2C1, I2C2, I2C3. Analog housings are yellow, digital white, I2C red. T power is red; XH power white. These orders/colours and upward-facing insertion are IMAGE_DERIVED from `hub-...-4-1.png`.
- USB-C and DC5521 open through the device bottom sidewall, with corresponding case reliefs, following `hub-...-2-2.png`. Device right maps to robot +X and device top to robot +Y, so USB-C faces robot -Y. This robot-relative rotation is **UNVERIFIED**, chosen for side access, not established by the robot photograph.
- Four bored cylindrical M3 spacers, four headed hub screws, four lower plate screws and four separate hex nuts. Threads are omitted. Hardware type/count is a requested preliminary mounting scheme, not verified supplied hardware. Hole locations come directly from `HUB_HOLE_1..4` and are checked against the shared rectangular pitch without assuming anchor numbering.
- One blue shrink-wrapped two-lobe pack body, two short black local leads, candidate DC5521 male barrel plug and female charging socket. Replacement product image establishes this form, but its applicability to the kit's 2500 mAh pack is UNVERIFIED; the replacement listing says 3000 mAh. The body's electrical metadata preserves the VERIFIED kit specification: **2S, listed 8.4 V, 2500 mAh**.
- A single joined U retention strap is clearly PRELIMINARY. Actual holder/strap material, mounting and retention are unknown. No exposed removable-cell holder is inferred.
- All five child occurrences are rigid-joined to `Beam_X_Main_Plate`.

## Parameters

No VERIFIED mechanical dimensions were found or added. The electrical specification is body metadata, not a dimension. Shared `UNVERIFIED_Hub_*` and `UNVERIFIED_Battery_*` parameters are consumed unchanged; hub underside is `params.hub_center(ctx.v)` and pack centre is `params.battery_center(ctx.v)`.

All added parameters use prefix `UNVERIFIED_Elec_`, status UNVERIFIED, and comments identifying what to measure. Suffixes are:

- Case/graphic: `Case_Radius`, `Case_Base_Height`, `Lid_Inset_X`, `Lid_Inset_Front`, `Lid_Inset_Rear`, `Graphic_Thickness`, `Wall`.
- Hardware: `Hole_Diameter`, `Standoff_Diameter`, `Screw_Diameter`, `Screw_Head_Diameter`, `Screw_Head_Height`, `Nut_Height`.
- Top row: `Motor_Row_Inset`, `Motor_Row_Gap`, `Motor_Width`, `Encoder_Width`, `Socket_Depth`, `Socket_Height`, `Servo_Width`, `Servo_Depth`.
- Grove: `Grove_Inset`, `Grove_Start_Y`, `Grove_Row_Pitch`, `Grove_Width`, `Grove_Depth`.
- Power/sidewall: `Power_Inset`, `Power_Start_Y`, `Power_Row_Pitch`, `T_Width`, `T_Depth`, `USB_Width`, `USB_Height`, `USB_Depth`, `Side_Port_Z`, `DC_Offset_X`, `DC_Outer_Diameter`, `DC_Depth`.
- Controls/access: `Button_Diameter`, `Button_Height`, `Boot_Y`, `Reset_X`, `Access_Length`, `Access_Height`.
- Battery/retention: `Battery_Lead_Length`, `Battery_Lead_Diameter`, `Battery_Plug_Length`, `Battery_Plug_Diameter`, `Strap_Width`, `Strap_Thickness`.

STANDARD comments identify approximate USB-C 8.9 x 3.2 mm envelope, PH/HY2.0 nominal 2 mm pitch and DC5521 5.5/2.1 mm mating designation. Housing envelopes remain UNVERIFIED; individual contacts and barrel centre pin are omitted. **JST XH normally has 2.50 mm pitch**, whereas OhStem's hub text says XH 2.0 and its plain-motor listing says XH 2.54. The module preserves the official connector labels and flags this mismatch instead of asserting a standard JST XH 2 mm interface. Actual mating parts must be inspected.

## Integration interfaces

Registers all 22 required `HUB_PORT_*` anchors, including `HUB_PORT_USBC` and `HUB_PORT_DC5521`. Top sockets point +Z; USB/DC point -Y. Grove anchor notes retain the actual slash labels. Also registers `HUB_BTN_BOOT`, `HUB_BTN_RESET`, `HUB_CENTER_TOP`, `IMU_CENTER`, `BATTERY_LEAD_EXIT`. IMU location is explicitly UNVERIFIED at the hub geometric centre because the sensor was not located. Battery anchor is the grouped pack-lead exit; local pigtail/plug bodies belong to electronics, and the wiring module owns the continuation to the hub. The project M1=FL, M2=FR, E1=RL, E2=RR map is not claimed as an official OhStem assignment.

Registers `HUB_BODY`, `USBC_ACCESS`, `PWR_ACCESS`, `GROVE_ACCESS`, `BATTERY`. USB access extends at least 35 mm outward and is receptacle width plus 10 mm. Power access conservatively encloses the DC withdrawal region and overhead T/XH area. Grove access is above the row. Keepouts are data only, not visible solids.

Before generating components, battery AABB is checked against supplied `MOTOR_*`, `WHEEL_*`, `SHAFT_*`, hub bounds and the full plate XY envelope over its Z range. Any overlap raises an actionable error naming conflicts; no shared parameter or placement is silently changed. Default shared placement puts the pack under the web with a 1 mm gap. The strap touches the pack envelope and plate. These checks cover the pack, not every accessory or cable.

## Validation and Fusion checks remaining

Passed the requested Python AST syntax command. A temporary in-memory utility fake also exercised default build control flow, all 22 port anchors, five rigid joins, required keepouts, parameter-name uniqueness and deliberate motor-collision rejection. No fake code was saved in `orc_k2/`.

Chassis/drive source files were not present during this authoring pass, so a complete assembled clearance check could not be performed on the host. The runtime check consumes their actual registered keepouts when integrated. In Fusion, inspect rounded sketch closure, socket/case Boolean cuts, screw/nut fit, spacer support on the perforated web, actual hub rotation, RESET actuator, and the battery/strap/pigtail/plug clearances against all motor, wheel, shaft and mounting hardware bodies. Check conservative access keepouts against intended wiring routes. Measure all UNVERIFIED dimensions and the real kit pack before manufacturing or ordering hardware. Rebuild after parameter changes; key extrude heights retain parameter expressions, while sketch coordinates are regenerated by `build(ctx)`.
