# RViz operator tools

Claim control, start LiDAR, and wait for the live map and navigation to be ready.
With **Guarded Nav Goal**, drag a destination and heading on the map. The amber
arrow is a staged pose, not a planned path; the vehicle stays still.

Press **Start** in Vehicle to confirm the pose. RViz uses the existing operator
gateway and waits for drive and Auto feedback before sending the goal.
Press **Stop** (or Space with RViz active) to clear the staged pose, cancel any
pending start and request a vehicle stop. On the robot this requests disarm.
It does not stop LiDAR. Re-select a goal before starting again.

On the real robot, **Claim/Release control** only manages the RViz operator lease.
Stop/disarm, wait for stationary odometry, and release the PS4 controls before choosing **Switch to PS4** or
**Switch to RViz** in Vehicle control source. The gateway checks and disarms the
drive before changing the firmware source. The panel confirms the switch only
after the gateway replies and live firmware state reports the requested source.
Switching does not arm RViz or reuse a staged goal. Switching to PS4 does not
require arming RViz; existing firmware motion safeguards remain in effect.

A software stop does not replace an independent power cutoff.
