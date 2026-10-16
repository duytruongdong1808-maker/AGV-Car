# Vendored source

Source: `https://github.com/AITT-VN/orc_hub_arduino_examples`

Pinned revision: `de3864343c048cdf53f035c10a20d2dd785860d4`.

Only the vendor's `lib/OhStemRobotics` directory is used. Board metadata is
copied separately to this project's `boards/` and `variants/` directories.

The production Yolo Uno pin aliases are corrected from OhStem's official board
package at commit `ccd4cfa1b8d610b8a4c8cbb8abafcec8bca2ddda`, path
`ohstem_esp32-3.0.4/variants/yolo_uno/pins_arduino.h`. In particular A7/A6 are
GPIO14/13, which MDV2 uses for M4; the example variant's former GPIO8/7 mapping
was incorrect. This project retains its native USB IDs and LED definitions.

Local adaptation: MotorDriverV2 accepts an optional checked local-motor writer.
The ORC runtime uses it to reserve independent M3/M4 LEDC timers and enforce
the M4 electrical lock; callers without a writer retain the upstream backend.

M4 also exposes a checked bus-only START/STOP matching the upstream MDV2
register-16 command (M4 mask, speed times ten). LiDAR sends that command before
positive local PWM and clears local pins before bus STOP; it never calls the
generic positive M4 writer. This restores vendor API parity, without asserting
that the I2C value is a physical power gate on every hub revision.
