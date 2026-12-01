ROLE: FDM print + fit reviewer (read-only on code; do NOT edit orc_k2/*.py; no Fusion access).
Working dir: D:\mecanum-autonomous-robot\fusion\HackerBu.

Review orc_k2/lidar_mount.py and docs/module_lidar_mount.md (the user's 2 printed parts: LiDAR box base+lid and the H-shaped fork; concept from the user's V4 in refs/user_v4/, review in docs/review_box_v4.md). Also read refs/user_v4/*.png and docs/reference_facts.md.

Check, by reading the code's geometry and parameters (do the arithmetic):
- FDM printability per printed body in its stated print orientation: flat bed face, wall >= 2 mm (2.4 preferred), overhangs/bridges, support needs, minimum feature size, hole tolerances (M3 clearance 3.4, nut traps 5.7 AF / depth >= 2.6, heat inserts if used), screw lengths vs stack heights (does each M3 actually reach its nut?), lid fit clearance, print time/material rough estimate.
- Fit to real hardware: which dimensions depend on UNVERIFIED Beam X lattice (hole pitch/diameter), LiDAR mounting bores, TB6612 board size; list the minimum measurements and propose a 10-minute "fit test coupon" (what features, which dims).
- Function: turret 100% exposed (scan band clear), cable exits, ventilation, serviceability (can you reach screws, open lid, unplug Grove with the box mounted?), stiffness of the fork cantilever (rough estimate of deflection if helpful).
Write docs/print_review.md: a prioritized list (BLOCKER / SHOULD / NICE) with concrete parameter changes (name -> value) the implementer can apply. Be concise.
