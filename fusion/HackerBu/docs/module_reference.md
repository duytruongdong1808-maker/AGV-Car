# Reference geometry module

`orc_k2/reference.py` builds `06_Reference_Geometry` with `Robot_Coordinate_Frame`, `Wheel_Axes`, and `Mounting_Reference_Planes`. It adds no solid bodies, masses, inertias, anchors or keepouts.

Frames: `base_footprint` at ground origin; `base_link` at nominal wheel axle height **by convention**; four contracted wheel frames at `WHEEL_CENTER_<corner>`; and the IMU frame at `IMU_CENTER`. The hidden IMU remains a geometric placeholder: its origin and point sketch are named `imu_link_UNVERIFIED` when its note is unverified or lacks verification. Frame axes are world-aligned; physical IMU orientation is unverified. Wheel anchors must agree with `params.wheel_center`, or the build raises a clear error.

A single 30 mm XYZ triad sketch contains three construction lines. Fusion `SketchLine` has no writable `name` property in the supplied stubs, so `X_fwd`, `Y_left`, and `Z_up` are stored as `ORC_K2/name` attributes on the respective lines. Each wheel axle is a construction sketch named `axle_<corner>`, along world Y through the centre, with total length equal to wheel width plus 20 mm.

Seven visible offset planes use parameter expressions: ground, plate top/bottom, axle, hub top, reserved LiDAR mount, and reserved front bumper. Hub-top anchor Z must agree with the shared parameter expression. The LiDAR plane reserves space for a future LDS02RR and printed mount; no LiDAR is modelled.

Added parameters, both **UNVERIFIED** (none newly VERIFIED):

- `UNVERIFIED_Reference_Lidar_Rise = 40 mm`: future printed mount height above hub top; build rejects values below 40 mm.
- `UNVERIFIED_Reference_Bumper_Gap = 5 mm`: reserved front expansion offset beyond `Chassis_Length/2`; measure the eventual sensor mount. Build rejects values below 5 mm.

`build(ctx)` writes `docs/frames.json` under the package's parent directory. It includes mm and metre values and explicit status/source for nominal wheel radius (VERIFIED nominal diameter/2), wheelbase/track (REPO_PROFILE), all four wheel axle centres (REPO_PROFILE XY and nominal VERIFIED radius-derived Z, with the ground-contact convention stated), geometric hub case centre, battery geometric centre and IMU position (UNVERIFIED). Hub centre means mid-height case centre, not the shared helper's underside reference. No current-default JSON is emitted outside the actual build, avoiding a stale claim about geometry that has not run in Fusion.

Required anchors: `PLATE_TOP_CENTER`, `BATTERY_ZONE`, `HUB_CENTER_TOP`, `IMU_CENTER`, and all four `WHEEL_CENTER_<corner>` names. No keepouts are consumed. Missing anchors raise named errors.

Host AST syntax checks passed. A temporary host fake verified seven frame origins, seven plane definitions, JSON mm/metre conversion, geometric hub centre, the IMU label, and rejection of an undersized LiDAR reserve. No fake was committed and the host test intercepted JSON writing. Plane `setByOffset(planarEntity, ValueInput)` was checked in the supplied API stubs. Integrator must run in Fusion and verify joint origins, 3D triad/axle sketch display, YZ plane offset toward +X, visible reference planes, expressions after parameter edits, and generated JSON values against the built electronics and drive geometry. Confirm the true IMU chip position and orientation before using `imu_link` for sensor transforms.
