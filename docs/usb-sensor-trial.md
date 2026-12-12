# Android USB sensor trial

This mode publishes real LiDAR scan, measured odometry and its TF to ROS using
one ESP32 USB CDC connection. It does not carry drive commands. Wi-Fi is still
the default; USB mode intentionally rejects drive, Nav2, the operator gateway
and HTTP telemetry to avoid starting a live control session during the trial.
Odometry is transmitted once per scan, not at the usual Wi-Fi drive-state rate.

1. Build and flash the current trial source normally with PlatformIO
   `pio run -e s3_serial -t upload` from `firmware/esp32_mecanum_controller`
   with the proper device selected. No calibration or motor interlocks are changed.
2. Set up Termux:API and run `pkg install python libusb termux-api` in native
   Termux. Keep the checkout in Termux private storage (e.g. `$HOME`) so the
   callback can execute. Connect the ESP32 using a data cable in USB host/OTG
   mode. Close any other program owning the serial device.
3. With the vehicle disarmed and stationary, run in native Termux from the repo
   root; approve the Android USB prompt. `--start` requests the LiDAR motor
   only, through the existing firmware safeguards.

   ```sh
   PYTHONPATH="$PWD/ros2_ws/src/vehicle_lidar" \
     python -m vehicle_lidar.usb_bridge serve --start
   ```

   If multiple devices are attached, put `--device /dev/bus/usb/...` before
   `serve`. The bridge listens only on 127.0.0.1:8769. Do not run the Wi-Fi
   LiDAR radar against the same vehicle during the test.
4. In Ubuntu/PRoot, from the matching checkout's `ros2_ws`, source Jazzy,
   rebuild and launch:

   ```sh
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install --packages-up-to vehicle_bringup
   source install/setup.bash
   ros2 launch vehicle_bringup robot_mapping.launch.py sensor_transport:=usb \
     gateway:=false drive:=false nav2:=false mirror_scan_left_right:=true rviz:=true
   ```

   RViz requires a working X11 setup. Set `rviz:=false` for headless checking.
   In separately sourced terminals, check `ros2 topic hz /scan`,
   `ros2 topic hz /odom`, and `ros2 run tf2_ros tf2_echo odom base_footprint`.
   The topics must stop producing new data when USB is unplugged. Reconnect and
   restart the Termux bridge explicitly to start LiDAR again. Do not interpret
   a previously cached TF as fresh odometry. If scan works but odometry is
   missing, check the trial firmware and encoder/IMU calibration.
