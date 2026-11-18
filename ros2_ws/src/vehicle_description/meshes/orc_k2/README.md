# ORC K2 Gazebo meshes

Regenerate by running `fusion/HackerBu/orc_k2/export_gazebo.py` in Fusion
against the saved ORC K2 design, then copy its exports into this directory.
The exporter and STL assets are supplied separately; no placeholder STLs are
included here.

The contract is **binary STL in millimetres**, in the original
`base_footprint` / Fusion world frame, with +X forward, +Y left and +Z up.
Do not re-centre individual meshes. Each URDF visual uses
`scale="0.001 0.001 0.001"`, zero rotation and an origin equal to the negative
of its link's world position. The URI prefix is
`package://vehicle_description/meshes/orc_k2/`.

| Link | Files | Link world position (m, at zero wheel angle) |
| --- | --- | --- |
| `base_link` | `chassis.stl`, `motors.stl`, `electronics.stl`, `lidar_box.stl`, `lidar_rails.stl` | `(0, 0, 0.035)` |
| `lidar_link` | `lds02rr.stl` | `(0.190, 0, 0.1005)` |
| `conveyor_link` | `conveyor_belt.stl`, `conveyor_frame.stl`, `conveyor_rollers.stl`, `conveyor_supports.stl`, `conveyor_hardware.stl` | `(0.023, 0, 0.165)` |
| `front_left_wheel_link` | `wheel_fl.stl` | `(0.085, 0.120, 0.030)` |
| `front_right_wheel_link` | `wheel_fr.stl` | `(0.085, -0.120, 0.030)` |
| `rear_left_wheel_link` | `wheel_rl.stl` | `(-0.085, 0.120, 0.030)` |
| `rear_right_wheel_link` | `wheel_rr.stl` | `(-0.085, -0.120, 0.030)` |

All 15 files are required for visualization and gpu_lidar self-scan validation.
The support cross-bars are mesh visuals, with no separate support collisions.
