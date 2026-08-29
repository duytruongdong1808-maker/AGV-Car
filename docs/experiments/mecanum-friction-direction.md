# Why the mecanum could not strafe, and what fixed it

Gazebo Harmonic 8.11.0, gz-physics 7.6.0 (DART), ROS 2 Jazzy.

## Symptom

`vy` commands produced no lateral motion at all. Ground truth read
`y = 0.000000` while `/odom` cheerfully reported over a metre of travel.

## What was actually wrong

Not DART, and not the friction tags. Both were working:

| Claim | Test | Result |
|---|---|---|
| DART ignores anisotropic friction | box on a plane, `mu=0.02` along `fdir1` vs `mu2=2.0` across, pulled by tilted gravity | slid **798.9 m** vs **0.0005 m**. DART implements it fully. |
| Another engine might help | same box under `bullet-featherstone` | **0.0005 m both ways** - bullet ignores `fdir1` entirely. Do not switch engines. |
| The tags are lost in URDF conversion | `gz sdf -p` on the converted URDF | `mu`, `mu2`, `fdir1`, `slip1`, `slip2` all present. |

The real cause: `fdir1` is interpreted **in the frame of the collision it is
attached to**. On a wheel, that frame spins. The friction direction therefore
swept through a full revolution several times a second and averaged to nothing.
Translation and rotation both collapsed.

## The fix

`gz:expressed_in` pins the direction to a frame that does not rotate:

```xml
<fdir1 gz:expressed_in="base_footprint">1 -1 0</fdir1>
```

This is a gz-physics extension rather than SDF spec (see sdformat#1300, which
tracks the spec side). It is real and implemented: the dartsim plugin binary
carries the string `gz:expressed_in` next to `fdir1`, links
`dart::dynamics::DynamicsAspect::setFirstFrictionDirectionFrame`, and warns
`Failed to get body node for [...], not setting friction direction frame` when
the name does not resolve.

Two details that cost time:

* **The frame must be `base_footprint`, not `base_link`.** `sdformat_urdf`
  lumps fixed-joint children into the root link, so `base_link` does not exist
  as a body in the converted SDF. Naming it produced exactly the warning above
  and silently fell back to the broken behaviour. Scoped names
  (`model::base_link`) and `__model__` fail the same way.
* **The `xmlns:gz` declaration must be on the `<robot>` root**, or xacro drops
  the attribute before Gazebo ever sees it.

Measured on a standalone spike world, strafing at `vy=0.4` for 5 s:

| `fdir1` frame | friction warnings | lateral travel |
|---|---|---|
| `base_link` (spike had a real one) | none | **4.045 m** |
| `model::base_link` | 4 | 0.000 |
| `__model__` | 4 | 0.000 |
| attribute absent (control) | none | 0.000001 |

## Tuning

`mu2` trades strafe against rotation: it is the grip across the roller axis, so
raising it helps the wheels bite during a turn and fights them during a strafe.

| `mu2` | strafe | yaw |
|---|---|---|
| 0.08 | 74% of command | 90% of command |
| 0.30 | 42% | 85% |

`0.08` is kept: it is both the better operating point and the physically
sensible one, since a real roller is nearly free in that direction.

## Two measurement traps

Both produced confident, wrong conclusions before being caught. They are the
reason `scripts/test/validate_mecanum_motion.sh` looks the way it does.

* **Wall-clock is not sim-clock.** The sim runs at RTF ~1.3 headless, and
  `ros2 topic echo --once` costs seconds per call, so sampling through ROS
  stretched a nominal 3 s window to over 9 s of simulated time. Velocities are
  now divided by elapsed *sim* time, read from `/stats`.
* **Yaw wraps.** A before/after difference cannot tell +4.5 rad from -1.8 rad.
  Under-measured rotation windows made yaw look *inverted* through two rounds
  of debugging; it never was. Yaw is now polled during the window and
  accumulated unwrapped.

`/odom` is wheel dead-reckoning and is never the reference here. It over-reports
by roughly 1.4x on the diagonal, which is genuine roller slip, and the test
asserts it stays within a slip factor of ground truth rather than matching it.
