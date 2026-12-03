# AGV adjustable extra LiDAR buffer

The operator can toggle an optional extra clearance margin using a fresh PS4
Triangle press or the RViz panel. The RViz panel accepts the extra distance in
centimeters. Both controls use the firmware's confirmed state. The existing
minimum stop clearance, speed-dependent clearance, obstacle checks, stale scan
handling, emergency stop and communication watchdog are never disabled or
reduced. This option changes only the scope of the existing firmware proximity
guard; it does not change Nav2 or redefine which control sources it protects.

Default to Off and a 10 cm configured extra margin. Limit input to 0–20 cm,
bounding the evaluated clearance inside the retained LiDAR scan radius.
Configuration is volatile and does not arm, move, or revive a mission.
Show Unavailable for stale or unsupported configuration; don't label Off as
Safety Off. Accept an RViz configuration only over the existing authenticated
session, and only when firmware confirms the robot is stationary and disarmed.
A held Triangle on boot/reconnect must not be treated as a fresh press.
