# AGV drive diagnostics

Keep all admission, handoff, watchdog, and collision decisions unchanged. Use the ROS
goal stamp to join the gateway request ID to the supervisor's admission decision;
use the goal UUID for accepted-goal results. Distinguish a persistent goal fence
from the smoother-zero wait and report collision authority state and sample age.
Include Nav2's original result text when supplied; never infer a result cause
from an empty code/message. Show the source and PS4 link in RViz, preserving
Unknown when the current drive snapshot cannot prove them.

Firmware records the PS4 gate from the actual arbitration path. Publish the
reason through the existing synchronized telemetry snapshot, HTTP status and
existing USB report (no serial output or new network work in the control loop).
Cover source, disconnect, neutral re-entry, missing/invalid/stale scan and
proximity hold in native tests. Exercise supervisor reject branches and result
logging without actuation; ROS and ESP32 builds are separate checks.

## Collect a run

1. Launch ROS/RViz from this revision and capture its terminal output. If using
   the ESP32 from this revision, read `ps4_drive_gate` from the vehicle's
   `/status` HTTP response or the existing USB status report. USB suppresses
   human status output while streaming binary LiDAR frames.
2. Check RViz's Source and PS4 status. Release relinquishes the UI lease; it does
   not change the firmware source. `available` means the sampled PS4 gate is
   open, not that a stick is pressed or motor output was verified. The existing
   motor fault and stop reason are still shown separately.
3. Match terminal `goal_dispatch` and `supervisor_admission` using
   `goal_stamp`; match accepted goals by `goal_uuid`. A collision authority
   block still needs the nearby collision monitor logs to tell invalid TF/input
   from an actual stop polygon. An empty Nav2 result error remains unknown.
4. If the goal fence is present, log it and keep motion disabled; these changes
   do not clear the fence, wait through an invalid scan, or change who may drive.
