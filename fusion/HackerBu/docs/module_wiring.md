# Wiring module

`orc_k2/wiring.py` builds `05_Wiring` and its four contracted children. Five separate swept bodies represent M1 to FL, M2 to FR, E1 to RL, E2 to RR and DC5521 to the battery. Each E cable combines power and encoder conductors in one six-wire envelope. All cables carry `mapping_source=user_project_wiring` and `status=PRELIMINARY`. The motor map comes from `params.CORNERS` and the canonical checklist at `D:/mecanum-autonomous-robot/docs/hardware/orc-k2-bringup-checklist.md`, not an OhStem port-to-corner claim. Cable geometry is **not proof of electrical correctness**.

Eight Grove references contain only construction lines and their mouth sketch points, named `GROVE_<n>_<printed_label>_free`. The 30 mm lines follow the registered insertion directions. No Grove cables or access-zone solids are created. Printed labels are extracted from electronics anchor notes.

Added parameters, all **UNVERIFIED** (none newly VERIFIED):

| Parameter suffix after `UNVERIFIED_Wiring_` | Default | Measure/check |
| --- | --- | --- |
| Motor_Diameter | 2 mm | Overall two-wire envelope |
| Encoder_Diameter | 3.5 mm | Six-wire harness envelope |
| Battery_Diameter | 3 mm | Battery lead envelope |
| Plug_Straight | 8 mm | Plug and strain-relief straight length, minimum 8 mm |
| Clearance | 4 mm | Free-route allowance for spline bow and installation |
| Service_Slack | 5 mm | Additional waypoint-polyline length in service bow |

The planner uses the four contracted hub motor anchors, matching motor/encoder connector anchors, DC5521 and battery-exit anchors, all eight Grove anchors, and all contracted drive/electronics keepouts. Missing inputs raise named errors. It registers no new anchors or keepouts. A private conservative full plate-web envelope prevents routing through guessed perforations; this may produce longer edge detours than the real Beam X waist permits. A sparse orthogonal A* route prefers height near/under the plate. Endpoint waypoints leave/approach along the outward connector directions for at least 8 mm and clear their enclosing boxes. An open service bow adds approximately 5 mm of polyline length where a clear segment is available; a build note explicitly records inability to add one.

All route segments undergo dense straight interpolation at at most 1 mm spacing and exact segment/AABB checks with cable-radius inflation. Exceptions apply **only** to the initial hub connector corridor (`HUB_BODY`, plus `PWR_ACCESS` for DC5521) and final motor/battery corridor. The cable's own motor is still an obstacle everywhere else. Wheels, shafts, USB-C and Grove access have no exemptions. Free-route grid coordinates add the separate clearance allowance; closely spaced connector mouths are checked against the physical cable radius rather than a fictitious larger plug.

Research inspected: hub top and side images, battery barrel-lead image, and installed-motor assembly image cited in `reference_layout.json`. DC5521 is selected because the battery image shows a male barrel lead and the hub research names DC5521; the real kit battery variant, mating dimensions, polarity, connector pitch and pin view still need verification. The unused charging branch shown in the replacement photo is not extended as a sixth harness. No custom connector solids are guessed.

Host validation passed: AST syntax check; routes from the actual electronics module's default port anchors to synthetic drivetrain anchors; all five cable paths; thin-box intersection rejection; endpoint-exception scope; and 5 mm added slack length. This is not a full-assembly test: the drive module was unavailable during the host check. No Fusion connection was used.

Integrator must inspect the actual fitted spline and sweep in Fusion. A fitted spline can bow between its interpolation points: the polyline check is an approximation, not a continuous spline certificate. Verify straight plug departure/arrival and tangency, bend radii, service slack, plate flange/fastener/strap clearance, cable-to-cable intersections, and all wheel/motor/shaft and USB-C access clearances with final anchors. A blocked connector corridor raises an error instead of silently disabling a keepout. Changing numeric parameters requires rebuilding the harness.
