# Future LiDAR integration

No LiDAR is installed on the current vehicle. The production firmware must not
initialize a LiDAR UART, assign speculative LiDAR GPIOs, or publish scan data.

The repository keeps the protocol parser in
`firmware/esp32_mecanum_controller/lib/ld19/ld19.h` so LD19 or LD06 support can
be added later without keeping a second probe firmware.

## Preferred architecture

For ROS 2 and Nav2, connect the LiDAR directly to the computer running ROS 2
through a 3.3 V-compatible USB-to-UART adapter. This keeps the high-rate scan
stream off the motor controller and avoids adding a scan-forwarding transport
to the ORC Control Hub firmware.

An LD19/LD06 uses a one-way 230400 8N1 UART stream. Its TX signal is 3.3 V
logic. The sensor needs a regulated 5 V supply and a common ground; verify the
adapter and power budget against the exact sensor datasheet before connecting
hardware.

## Optional ORC Control Hub route

The ESP32-S3 can receive the stream through a suitable exposed digital GPIO,
but the exact connector and GPIO must be confirmed on the real hub. Do not add
a guessed pin to `hardware_map.h`. This route also requires firmware transport
to forward complete scans to the ROS 2 computer, so it is a fallback rather
than the default architecture.

When hardware is available:

1. Confirm the exact LiDAR model and electrical interface from its datasheet.
2. Confirm the chosen hub connector exposes a free 3.3 V UART RX-capable GPIO.
3. Power the LiDAR from a verified regulated 5 V source and join grounds.
4. Verify repeated `0x54 0x2C` frame headers at 230400 baud before enabling the
   retained parser.
5. Record the measured connector, GPIO, supply, and mount pose in the hardware
   configuration and documentation.

## References

- [LDROBOT LD19 datasheet](https://www.ldrobot.com/images/2023/05/23/LDROBOT_LD19_Datasheet_EN_v2.6_Q1JXIRVq.pdf)
- [OhStem example of UART on a Yolo UNO digital port](https://wiki.ohstem.vn/tram_giam_sat/dc01)
