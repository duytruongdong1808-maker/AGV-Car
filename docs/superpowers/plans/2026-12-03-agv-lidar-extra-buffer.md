# AGV extra LiDAR buffer implementation plan

> For agentic workers: Verify each step through the native tests and CI.

1. Test baseline clearance, non-negative bounded extra clearance, obstacle
   blocking at the added margin, and genuine Triangle edges. Wire the option
   into the control loop without changing stale scan handling or motion authority.
2. Add separate optional authenticated drive-link configuration and telemetry
   packets so the existing READY/ARM/STOP/STATE behavior remains compatible.
   Test encoding, replay rejection, stationary application, and telemetry expiry.
3. Reuse the authenticated RViz operator command path for one explicit apply
   request. Read the actual configuration from the drive status snapshot;
   keep the Stop controls and status separate from the new option.
4. Verify the Python and native C++ tests, run the board/ROS/Gazebo workflows,
   and integrate only into fix/wifi_controller after checks pass. Do not
   flash or move a real robot in this task.
