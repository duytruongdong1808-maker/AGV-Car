# Development tools

This directory contains offline development utilities, not runtime ROS nodes or
firmware code.

## Simulation map generation

`simulation/generate_map_from_world.py` renders the checked-in occupancy map
from the static box collision geometry in the SDF world. The parser shared by
the generator and navigation acceptance checks lives in
`simulation/sdf_geometry.py`.

Regenerate the demo map from the repository root with:

```bash
python3 tools/simulation/generate_map_from_world.py
```

After regeneration, run the map/world consistency test before accepting the
new assets:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon test --packages-select vehicle_navigation
colcon test-result --verbose
```

The tools depend only on the Python standard library. Keep geometry parsing in
`sdf_geometry.py` so map generation and collision validation use the same
source of truth.
