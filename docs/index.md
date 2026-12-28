# PlusLib Documentation

**Project credit: Bird’s Aren’t Real (RECF Team 3796B).**

[Install PlusLib](./download.md) in a V5 PROS project. If you want a starting point for your own robot, the [annotated main.cpp](./example-main.md) shows the chassis configuration and driver control together.

## Find a motion or setting

- **Drive a straight distance.** Use [moveDistance](./tutorials/6_lateral_motion.md#move-distance) to drive inches along a field heading. If you already know the destination coordinates, use [heading lock](./tutorials/6_lateral_motion.md#hold-a-straight-line-with-heading-lock) instead.
- **Change one waypoint.** In [Pure Pursuit: per-waypoint parameters](./tutorials/7_pure_pursuit.md#per-waypoint-parameters), `{12, 24, {.maxSpeed = 45}}` caps the approach to `(12, 24)` at 45. The next leg uses the path’s speed again unless you override it there too.
- **Let the path choose a heading.** [Pure Pursuit: natural headings](./tutorials/7_pure_pursuit.md#natural-headings) shows how `pluslib::pose::natural` uses the incoming and outgoing directions. On a [single move to a pose](./tutorials/6_lateral_motion.md#choose-the-final-heading-automatically), there is no next waypoint to look ahead to.
- **Hand off before a waypoint.** [Motion Chaining: early exit at one waypoint](./tutorials/8_motion_chaining.md#early-exit-at-one-waypoint) explains how `minSpeed` and `earlyExitRange` work together and when the next leg starts.
- **Tune for more than one distance or angle.** [PID Tuning: optional gain scheduling](./tutorials/4_pid_tuning.md#optional-gain-scheduling) explains when to choose gains by the size of the move or by the error left to correct.
- **Correct odometry drift with wall sensors.** [Distance sensors and wall localization](./distance-sensors.md) explains how to opt in to wall resets or EKF fusion in the 0.3.0 source build.
- **Add optional tools.** Browse the [PlusLib Extensions](./extensions.md) for individually installable add-ons. None are required for the core library.

**Existing projects:** LemLib 0.5.6 examples work with PlusLib. You can keep your `lemlib/...` headers and `lemlib::` names. For new code, use `#include "pluslib/api.hpp"` and `pluslib::`.

```{toctree}
:hidden:
:maxdepth: 1
:caption: Home

self
./about
./download
./extensions
./contribute
./support
```

```{toctree}
:maxdepth: 1
:caption: Tutorials

./tutorials/1_getting_started
./example-main
./tutorials/2_configuration
./tutorials/3_driver_control
./tutorials/4_pid_tuning
./tutorials/5_angular_motion
./tutorials/6_lateral_motion
./tutorials/7_pure_pursuit
./tutorials/8_motion_chaining
```

```{toctree}
:maxdepth: 2
:titlesonly:
:caption: API reference

./api/index
```

```{toctree}
:maxdepth: 1
:caption: Further reading

./pluslib-motions
./gain-scheduling
./distance-sensors
```
