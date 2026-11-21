# vehicle_simulation

Gazebo Harmonic assets and startup for the mecanum simulation. `sim.launch.py`
starts the selected world, renders the robot Xacro through
`vehicle_description`, spawns it, bridges `/clock`, `/scan`, and
`/ground_truth/odom`, and activates the simulated joint-state and mecanum
controllers.

The package owns simulation only. It does not start SLAM, AMCL, Nav2, teleop
arbitration, or a physical ROS-to-ESP32 bridge.

## Launch

```bash
ros2 launch vehicle_simulation sim.launch.py headless:=true
```

`world` defaults to `worlds/test_world.sdf`; set `headless:=false` to include
the Gazebo GUI. Use `vehicle_bringup` for the supported end-to-end stack.

## Warehouse Nav2 demo

The warehouse has a green start bay, staggered crates that narrow the aisle
between the racks, and a yellow delivery bay. A blue cart loops across the
aisle exit. In simulation, Nav2 uses differential-drive motion with zero
lateral velocity. Start Gazebo and RViz from the sourced workspace:

```bash
world="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/warehouse_demo.sdf"
ros2 launch vehicle_bringup bringup.launch.py world:="$world" \
  slam:=true nav2:=true headless:=false rviz:=true
```

In RViz, use **Nav2 Goal** to select the delivery bay. For a measured run,
start the cart ground-truth bridge in another sourced terminal:

```bash
ros2 run ros_gz_bridge parameter_bridge '/warehouse_cart/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'
```

Once Nav2 is active, run the validator from the repository root. It uses the
static collision geometry and the live position of the cart, whose 0.48 m
diameter is checked conservatively with a square envelope.

```bash
export VEHICLE_TEST_WORLD="$(ros2 pkg prefix vehicle_simulation)/share/vehicle_simulation/worlds/warehouse_demo.sdf"
python3 scripts/test/validate_nav_goal.py --goal-x 4.6 --goal-y 1.65 \
  --dynamic-obstacle-topic /warehouse_cart/odom --dynamic-obstacle-size 0.48 0.48
```

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select vehicle_simulation
```
