# RViz operator tools

`OperatorPanel` uses the ROS operator lease and command services. Claim control
before using LiDAR, Arm/Disarm, Manual/Auto, or STOP. For Manual, focus the panel
and hold W/A/S/D or Q/E. Leaving the panel or losing the lease clears the keys.
Press Space while the panel has focus or use the STOP button.

In Auto, use `GuardedNavGoalTool` to drag a goal on the live map. It emits a
candidate to the panel, not a raw Nav2 command. The panel checks the map frame
and current lease and sends the request through the operator service.

There are no saved-map, home, exploration, or PS4 switch controls here. This is
a software control interface, not a substitute for the independent power cutoff.
