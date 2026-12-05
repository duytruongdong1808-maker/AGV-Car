# RViz operator tools

Claim control, start LiDAR, and wait for the live map and navigation to be ready.
With **Guarded Nav Goal**, drag a destination and heading on the map. The amber
arrow is a staged pose, not a planned path; the vehicle stays still.

Press **Start** in Vehicle to confirm the pose. RViz uses the existing operator
gateway and waits for drive and Auto feedback before sending the goal.
Press **Stop** (or Space with RViz active) to clear the staged pose, cancel any
pending start and request a vehicle stop. On the robot this requests disarm.
It does not stop LiDAR. Re-select a goal before starting again.

There are no saved-map, manual-motion, Home, exploration, or PS4 controls in
this panel. This software stop does not replace an independent power cutoff.
