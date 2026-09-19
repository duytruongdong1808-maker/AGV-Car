# Repository-level tests

Tests that belong to a ROS package or the ESP32 firmware stay beside that
subsystem. This directory is reserved for repository setup and integration
tests that do not belong to one package.

Run the Windows WSL installer state tests with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass `
  -File .\tests\setup\test_install_wsl_ubuntu.ps1
```

ROS package tests live under `ros2_ws/src/vehicle_*/test/`, firmware GoogleTest
cases live under `firmware/esp32_mecanum_controller/test/`, and end-to-end
simulation checks live under `scripts/test/`.
