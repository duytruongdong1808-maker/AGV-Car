# RViz control-source selector

- Keep the operator lease separate from drive authority. Add real-robot
  RViz/PS4 buttons; use the existing lease-scoped set_control_source command.
- Require current firmware state, idle/disarmed drive and neutral PS4 input.
  Clear staged goals, keep STOP available, and block Start while switching.
- Check the request ID and require the correlated gateway reply plus live
  firmware source confirmation before displaying success. Display rejection
  and timeout without assuming the source changed. Never auto-arm.
- Test the UI gate and confirmation logic without hardware. Restore the
  diagnostic test assertions that failed on the preceding ROS CI. The user
  owns any live vehicle test and firmware upload.
