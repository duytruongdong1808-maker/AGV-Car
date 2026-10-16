# Source provenance

The USB protocol, USB/TCP bridge, LaserScan node and radar HTML/server originate
from `D:/HCMUT/lidar-home-test/lidar-home-test/android_ros2` and `radar`.
The dashboard layout/canvas/settings are retained. Local changes add the ORC_K2
M4/A0 identity, electrical lock, Linux ports, replay labelling and shared ROS TCP
fanout. The original project is not modified.

Firmware LDS02RR decoder and dependencies retain upstream Apache-2.0 headers
and LICENSE; see `firmware/esp32_mecanum_controller/lib/LDS02RR/VENDOR.md`.
Firmware aggregation and watchdog helpers/tests come from the reference
project's `src/ros_scan.h`, `src/bench_logic.h`, and `test/ros_scan_test.cpp`.
