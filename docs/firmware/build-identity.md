# Firmware build identity

The firmware keeps the `lds02rr-usb.v1` protocol label and `orc-lds02rr-8`
firmware label. ORC_K2 hello and status records add `firmware_control_revision`
and build provenance fields so a host can distinguish the fixed control
contract from earlier images. Revision `3` identifies the D5/D6 + TB6612
contract. The host permits ORC_K2 START only when both hello and status report
integer revision `3` (`firmware/esp32_mecanum_controller/scripts/build/generate_build_metadata.py`,
`ros2_ws/src/vehicle_lidar/vehicle_lidar/protocol.py`,
`ros2_ws/src/vehicle_lidar/vehicle_lidar/radar.py`).

The identity fields are `source_revision` (Git HEAD or `unknown`),
`source_dirty`, `source_dirty_known`, `build_environment`, and
`source_fingerprint`. The fingerprint is a stable SHA-256 value over firmware
sources, board and variant files, PlatformIO configuration, build generators,
and the two robot parameter YAML files used by firmware generation. It excludes
secrets, documentation, tests, and build outputs. No timestamp, Wi-Fi
credential or password is read, hashed, or printed.

The fingerprint identifies these selected source inputs; it is not a byte-for-byte
digest of the final binary. It does not include installed external toolchains or
package contents, or private values supplied outside the tracked source inputs.

When Git is available, `source_dirty` says whether a production build input has
an uncommitted change and `source_dirty_known` is `true`. Without Git,
`source_revision` is `unknown`, `source_dirty` is `false`, and
`source_dirty_known` is `false`; in that case `false` does not establish that
the source was clean. The source fingerprint still identifies the actual
included input contents.

PlatformIO writes the generated metadata header to the selected environment's
build directory, for example `.pio/build/s3_serial/firmware_build_metadata.h`.
The checked-in `include/firmware_build.h` exposes that generated header to
firmware code. This keeps concurrent environment builds from sharing generated
identity data.

If `include/wifi_secrets.h` is absent, the firmware builds with empty Wi-Fi
credentials. Wi-Fi telemetry stays disabled; the build does not create or modify
a secrets file.
