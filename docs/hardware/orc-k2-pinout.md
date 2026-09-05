# ORC Control Hub — pinout worksheet

**Status: nothing below is measured yet.** Every cell marked `?` is an unknown
that blocks Phase 2. This file is the only sanctioned place for these numbers;
once measured, copy them into
`firmware/esp32_mecanum_controller/include/hardware_map.h`, which refuses to
drive motors while its constants still hold sentinel values.

## Why this worksheet exists

OhStem publishes no schematic, no datasheet and no Arduino library for the ORC
Control Hub. Its documentation site carries competition rules and a block-based
course; nothing electrical. The board is an ESP32-S3 (dual-core Xtensa LX7at
240 MHz, 8 MB PSRAM, Wi-Fi + BLE 5) with an integrated motor driver and a
6-axis IMU, and that is the extent of what is public.

So these values cannot be looked up, inferred, or guessed. They have to be
measured on the bench with `firmware/orc_probe/`.

## Procedure

Run the four probe environments **one at a time, in this order**. The first
three only listen; the fourth drives pins.

```bash
cd firmware/orc_probe
pio run -e scan_i2c      -t upload -t monitor    # 1. IMU address + identity
pio run -e probe_inputs  -t upload -t monitor    # 2. encoder channels
pio run -e probe_uart    -t upload -t monitor    # 3. LiDAR UART pins
pio run -e probe_outputs -t upload -t monitor    # 4. motor pins — SEE WARNING
```

**Before step 4:** chassis on blocks or wheels off, candidate pins checked with
a meter, and `kCandidates` in `src/probe_outputs.cpp` filled in by hand. That
array ships empty on purpose — an unattended flash must not move anything. Any
key in the serial monitor stops everything.

## 1. IMU (step 1)

| Field | Value | Notes |
| --- | --- | --- |
| SDA | `?` | GPIO number |
| SCL | `?` | GPIO number |
| I2C address | `?` | |
| Identity register value | `?` | Raw byte — record it even if unrecognised |
| Chip family | `?` | MPU6050 / ICM-42670 / QMI8658 / LSM6DS3 / other |

Record the identity byte, not just the address. MPU6050, ICM-42670 and QMI8658
share addresses but have incompatible register maps, so the address alone does
not tell Phase 3 which driver to write.

## 2. Encoders (step 2)

The kit ships **2 encoder motors and 2 without**. Expect exactly two pairs.
Finding four means the hardware differs from what this whole plan assumes —
stop and say so before continuing.

| Wheel | Channel A | Channel B | Resting level | Notes |
| --- | --- | --- | --- | --- |
| ? | `?` | `?` | `?` | which physical wheel |
| ? | `?` | `?` | `?` | |

| Derived value | Value | How to measure |
| --- | --- | --- |
| Ticks per wheel revolution | `?` | Turn the wheel exactly 10 revolutions by hand, read the PCNT count, divide by 10. Include the gearbox — this is per **wheel**, not per motor shaft. |

## 3. Motors (step 4)

Record the interface style first: a pair of pins per motor is usually either
`IN1`/`IN2` (both PWM-capable, direction by which one is driven) or `PWM`+`DIR`
(one speed pin, one level pin). Which one it is changes the driver in Phase 2.

| Motor position | Pin 1 | Pin 2 | Interface style | Forward = ? |
| --- | --- | --- | --- | --- |
| Front left | `?` | `?` | `?` | |
| Front right | `?` | `?` | `?` | |
| Rear left | `?` | `?` | `?` | |
| Rear right | `?` | `?` | `?` | |

| Derived value | Value | How to measure |
| --- | --- | --- |
| PWM deadband duty | `?` | Ramp duty up from 0 and note where the wheel first turns. |
| Usable PWM frequency | `?` | |

## 4. LiDAR UART (step 3)

| Field | Value | Notes |
| --- | --- | --- |
| RX pin (into ESP32) | `?` | |
| TX pin | `?` | Unused by LD19, which free-runs |
| Grove connector used | `?` | |
| Connector supply voltage | `?` | Measure it. LD19 wants 5 V; if the Grove port only offers 3.3 V you need a buck, and that is a wiring finding, not a software problem. |

## 5. Drivetrain geometry

None of these can be read off a datasheet either: the ORC K2 chassis is
assembled from metal bars, so its dimensions are whatever you built. Measure
after the frame is final and copy into `config/robot/robot_params_real.yaml`.

| Field | Value | How to measure |
| --- | --- | --- |
| Wheel radius (effective) | `?` | Nominal is ~0.030 m for the 60 mm mecanum wheels, but a mecanum wheel contacts the floor through a roller, so the effective radius differs. Roll the wheel 10 turns along the floor and divide the distance. |
| `wheel_base_x` | `?` | Half the front-to-rear wheel centre distance |
| `wheel_base_y` | `?` | Half the left-to-right wheel centre distance |
| `chassis_length` | `?` | |
| `chassis_width` | `?` | |
| LiDAR mount offset x / y / z | `?` | Relative to `base_link`, matching the URDF |

## 6. Power

| Field | Value | Notes |
| --- | --- | --- |
| Battery | 2S LiPo 8.4 V 2500 mAh | From the kit |
| Motor supply voltage | `?` | Measure at the motor terminals under load |
| Logic supply | `?` | |

## Surprises encountered

Write down anything that contradicted an assumption here. This section is worth
more than the tables — the tables record what is true, this records what nearly
sent you the wrong way. Two already found in simulation, as examples of the kind
of thing worth capturing:

- A tall narrow obstacle box toppled the instant it was given a velocity, which
  looked like a physics bug and was a centre-of-mass problem.
- `gz:expressed_in` on the wheel friction direction is load bearing; without it
  the direction vector rotates with the wheel and averages to zero, and strafe
  measured exactly 0.000000 m.

---

Once every `?` above is filled in, Phase 2 can begin: fill `hardware_map.h`,
fill `robot_params_real.yaml`, and the firmware stops refusing to drive.
