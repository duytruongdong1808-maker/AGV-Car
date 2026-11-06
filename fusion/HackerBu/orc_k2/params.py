"""Shared ORC K2 parameters (single source for every builder module).

All lengths are millimetres. Each entry becomes a Fusion User Parameter.
Status tags:
  VERIFIED     - stated as a number by an official OhStem source.
  REPO_PROFILE - taken from config/robot/robot_params_real.yaml ("user-confirmed
                 profile", not yet bench-measured). Exposed as UNVERIFIED_*.
  UNVERIFIED   - placeholder chosen to make a coherent preliminary model.
                 NEVER use as a manufacturing dimension.

Module-specific parameters live in each module's PARAMS list (same tuple
format) and must be prefixed UNVERIFIED_ unless VERIFIED.

Frame (ROS REP-103): +X forward, +Y left, +Z up. World origin = base_footprint
(ground plane, centre between the four wheel contact points). Every occurrence
keeps an identity transform, so component space == world space.
"""

# (name, value, unit, status, source/comment)
SHARED = [
    # --- verified ---
    ("Chassis_Length", 225.0, "mm", "VERIFIED", "OhStem Beam X product page: 22.5 cm x 16 cm (length along robot X)"),
    ("Chassis_Width", 160.0, "mm", "VERIFIED", "OhStem Beam X product page: 22.5 cm x 16 cm (along robot Y)"),
    ("Wheel_Diameter", 60.0, "mm", "VERIFIED", "OhStem ORC K2 intro: mecanum wheel 60 mm (nominal)"),
    ("Motor_Bolt_Length", 25.0, "mm", "VERIFIED", "OhStem K2 assembly guide: M3x25 bolts + locking nuts for motors"),
    ("Motor_Bolt_Diameter", 3.0, "mm", "VERIFIED", "M3 per assembly guide"),
    # --- repo profile (not bench measured) ---
    ("UNVERIFIED_Wheelbase", 170.0, "mm", "REPO_PROFILE", "robot_params_real.yaml chassis_length=0.170 (front-rear axle c-c); measure"),
    ("UNVERIFIED_Wheel_Track", 240.0, "mm", "REPO_PROFILE", "robot_params_real.yaml chassis_width=0.240 (left-right wheel c-c); measure"),
    ("UNVERIFIED_Wheel_Width", 40.0, "mm", "REPO_PROFILE", "robot_params_real.yaml wheel_width=0.040 nominal; measure"),
    # --- placeholders ---
    ("UNVERIFIED_Chassis_Thickness", 2.0, "mm", "UNVERIFIED", "Beam X plate thickness not published; measure"),
    ("UNVERIFIED_Plate_Bottom_Z", 45.0, "mm", "UNVERIFIED", "height of Beam X underside above ground; measure on assembled robot"),
    ("UNVERIFIED_Motor_Body_Length", 65.0, "mm", "UNVERIFIED", "gear motor length along shaft-normal axis; measure"),
    ("UNVERIFIED_Motor_Body_Width", 22.0, "mm", "UNVERIFIED", "gear motor width; measure"),
    ("UNVERIFIED_Motor_Body_Height", 19.0, "mm", "UNVERIFIED", "gear motor height; measure"),
    ("UNVERIFIED_Shaft_Diameter", 5.5, "mm", "UNVERIFIED", "output shaft across flats/diameter; measure"),
    ("UNVERIFIED_Coupler_Length", 12.0, "mm", "UNVERIFIED", "wheel coupler (truc noi) length; measure"),
    ("UNVERIFIED_Hub_Length", 90.0, "mm", "UNVERIFIED", "ORC Control Hub length (along robot X); not published"),
    ("UNVERIFIED_Hub_Width", 70.0, "mm", "UNVERIFIED", "ORC Control Hub width (along robot Y); not published"),
    ("UNVERIFIED_Hub_Height", 18.0, "mm", "UNVERIFIED", "ORC Control Hub height incl. case/connectors; not published"),
    ("UNVERIFIED_Hub_Hole_Spacing_X", 80.0, "mm", "UNVERIFIED", "hub mounting hole pitch X; not published"),
    ("UNVERIFIED_Hub_Hole_Spacing_Y", 60.0, "mm", "UNVERIFIED", "hub mounting hole pitch Y; not published"),
    ("UNVERIFIED_Hub_Standoff_Height", 8.0, "mm", "UNVERIFIED", "standoff height between plate top and hub underside"),
    ("UNVERIFIED_Hub_Center_X", -10.0, "mm", "UNVERIFIED", "hub centre X on plate (robot frame)"),
    ("UNVERIFIED_Hub_Center_Y", 0.0, "mm", "UNVERIFIED", "hub centre Y on plate (robot frame)"),
    ("UNVERIFIED_Battery_Length", 75.0, "mm", "UNVERIFIED", "2S 2500mAh pack length; measure"),
    ("UNVERIFIED_Battery_Width", 40.0, "mm", "UNVERIFIED", "2S pack width; measure"),
    ("UNVERIFIED_Battery_Height", 20.0, "mm", "UNVERIFIED", "2S pack height; measure"),
    ("UNVERIFIED_Battery_Center_X", 0.0, "mm", "UNVERIFIED", "battery centre X (robot frame)"),
    ("UNVERIFIED_Battery_Center_Y", 0.0, "mm", "UNVERIFIED", "battery centre Y (robot frame)"),
    ("UNVERIFIED_Battery_Mount", 0.0, "", "UNVERIFIED", "0 = under the plate between the axles, 1 = on top of the plate"),
]

# Wheel / motor corner table. Port mapping is from the user's project wiring
# (docs/hardware/orc-k2-bringup-checklist.md: M1 FL, M2 FR, E1 RL+enc, E2 RR+enc),
# NOT from OhStem documentation.
CORNERS = {
    #       sx  sy  encoder  port   ros frame
    "FL": (+1, +1, False, "M1", "front_left_wheel"),
    "FR": (+1, -1, False, "M2", "front_right_wheel"),
    "RL": (-1, +1, True, "E1", "rear_left_wheel"),
    "RR": (-1, -1, True, "E2", "rear_right_wheel"),
}


def table(params_list=None):
    """name -> default value for the shared table (plus an optional extra list)."""
    out = {p[0]: p[1] for p in SHARED}
    for p in params_list or []:
        out[p[0]] = p[1]
    return out


# Geometry helpers take `v`: a name -> value(mm) dict. At build time this is
# ctx.v, read back from the Fusion User Parameters (so edits made in Fusion's
# Change Parameters dialog drive the next rebuild).

def wheel_radius(v):
    return v["Wheel_Diameter"] / 2.0


def axle_z(v):
    """Wheel axle height = nominal wheel radius (wheel resting on ground)."""
    return wheel_radius(v)


def plate_bottom_z(v):
    return v["UNVERIFIED_Plate_Bottom_Z"]


def plate_top_z(v):
    return v["UNVERIFIED_Plate_Bottom_Z"] + v["UNVERIFIED_Chassis_Thickness"]


def wheel_center(v, corner):
    sx, sy = CORNERS[corner][0], CORNERS[corner][1]
    return (sx * v["UNVERIFIED_Wheelbase"] / 2.0, sy * v["UNVERIFIED_Wheel_Track"] / 2.0, axle_z(v))


def wheel_inner_y(v, corner):
    """Signed y of the wheel's inboard face."""
    sy = CORNERS[corner][1]
    return sy * (v["UNVERIFIED_Wheel_Track"] / 2.0 - v["UNVERIFIED_Wheel_Width"] / 2.0)


def hub_center(v):
    """Centre of the hub underside (x, y, z)."""
    return (v["UNVERIFIED_Hub_Center_X"], v["UNVERIFIED_Hub_Center_Y"],
            plate_top_z(v) + v["UNVERIFIED_Hub_Standoff_Height"])


def battery_center(v):
    """Geometric centre of the battery pack (x, y, z)."""
    h = v["UNVERIFIED_Battery_Height"]
    if v["UNVERIFIED_Battery_Mount"] >= 0.5:
        z = plate_top_z(v) + h / 2.0
    else:
        z = plate_bottom_z(v) - h / 2.0 - 1.0
    return (v["UNVERIFIED_Battery_Center_X"], v["UNVERIFIED_Battery_Center_Y"], z)
