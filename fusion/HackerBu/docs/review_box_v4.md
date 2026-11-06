# Review of user's LiDAR Box V4 (refs/user_v4/)

Files: `LiDAR Box_Base_V4.stl`, `LiDAR Box_Top_V4.stl`, `LiDAR Fork_V4.stl` — designed in the native frame of the
LDS02RR STEP (turret axis at x=y=0, base top z=0; top-cover holes sit on the turret and on the motor pulley at x≈-53).

| Part | bbox (mm, native LiDAR frame) | volume | mesh |
| --- | --- | --- | --- |
| Box_Base | X -76.65..49.00, Y -54.80..49.71, Z -10.60..19.70 | 101.7 cm³ | closed, 0 bad edges |
| Box_Top | X -76.65..49.00, Y -54.80..49.71, Z 15.60..24.10 | 38.5 cm³ | closed |
| Fork | X -73.82..46.17, Y 53.45..222.28, Z -32.35..5.00 | 62.5 cm³ | closed |

Concept (keep it): a printed box enclosing the LiDAR base, a lid, and an H-shaped "fork" bracket that carries the box
from the robot chassis; slotted holes at both ends of the fork for adjustment.

Problems found (measured with refs/user_v4/slice.py ray test and slices):
1. Scan blocked: box walls rise to z=19.7 and the lid to 24.1 while the turret spans z -7.3..18.5. Rays from the turret
   axis are blocked in 360/360 directions for z=6..18 and 322/360 for z=0..3. The LiDAR cannot see out.
2. Lid collides with the turret: at z=16 lid material is at r=29.0 mm from the axis; turret radius is 34.85.
3. Fork does not touch the box: box ends at y=49.71, fork starts at y=53.45 (3.7 mm gap) — no bolted overlap.
4. Printability in the file orientation: Box_Top 5130 mm² and Fork 6720 mm² of >45° downward overhang above the bed.
5. No TB6612 compartment identified (user wants the TB6612 driver inside the box).
