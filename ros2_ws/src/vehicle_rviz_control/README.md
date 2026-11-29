# ORC K2 RViz Control Center

The RViz panel uses the shared gateway API at `/robot/operator/*`. Claim the
exclusive operator lease before sending commands. Other connected clients
remain read-only. Releasing the lease starts the configured stop, cancel and
disarm handoff.

The Navigation profile removes RViz's direct Nav2 goal and initial-pose tools.
Use the panel's map-frame goal fields and initial-pose fields so commands pass
through the gateway checks. Manual keyboard driving requires focus in this
panel; hold W/A/S/D and Q/E, and press Space for STOP. Translation is capped at
0.35 m/s and turn rate at 1.20 rad/s, matching the existing Dashboard limits.

The Map and Home controls use the gateway's existing guarded map, initial-pose
and Home commands. Frontier controls are available when the gateway launch has
`explore_enabled:=true`. Runtime Mapping/Localization mode switching is not
yet provided by this panel.
