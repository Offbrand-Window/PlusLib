# PlusLib

**Project credit: Bird’s Aren’t Real (RECF Team 3796B).**

PlusLib is a C++ motion-control library for VEX V5 differential-drive robots using PROS. Follow a list of field coordinates, approach a waypoint at a chosen heading, or drive a signed distance in inches. Tune with fixed PID gains or schedule different gains for different distances and turns.

## Distance sensors in the 0.3.0 source build

[Set up wall localization](docs/distance-sensors.md). Enable an extended Kalman filter or repeated wall resets for a match-loader approach. Standard odometry stays active until you opt in. The published 0.2.1 release below predates these features. To try the 0.3.0 source build, run `pros make template` from the repository root and install the resulting `PlusLib@0.3.0.zip` using the guide.

## Optional extensions

Browse [PlusLib Extensions documentation](https://offbrand-window.github.io/PlusLib-Extensions/) for individually installable extras, including AutoGrab and LiftCalibration. None are included in or required by the core PlusLib template. See the [extension setup and CLI guide](docs/extensions.md) or the [extensions repository](https://github.com/Offbrand-Window/PlusLib-Extensions) for installation, removal and source code.

## Install the compiled PROS template

1. Start with a V5 PROS 4.2.1 or 4.2.2 project. If migrating an existing robot project, back it up or create a branch. Do **not** install LemLib and PlusLib together: they share headers and native symbols. If LemLib is installed, record its version, then run `pros c uninstall LemLib` in the backed-up project before applying PlusLib.
2. Download [**PlusLib@0.2.1.zip**](https://github.com/Offbrand-Window/PlusLib/releases/download/v0.2.1/PlusLib%400.2.1.zip) (the compiled template, *not* GitHub's source-code zip).
3. In the PROS integrated terminal in your robot project:

   ```sh
   pros c fetch "/path/to/PlusLib@0.2.1.zip"
   pros c apply PlusLib@0.2.1
   pros make
   ```

4. For new code, include `"pluslib/api.hpp"` and use `pluslib::Chassis`. Existing LemLib 0.5.6 examples can keep their `lemlib/...` headers (including `"lemlib/api.hpp"`) and `lemlib::` names. Both namespaces refer to the same implementation. Rebuild *all* code that uses the headers when changing versions.

### Optional: install from the versioned depot

Instead of manually downloading/fetching the zip, users of the public release can register the depot once, then apply the template in their V5 project. The same migration warning above applies.

```sh
pros c add-depot PlusLib https://raw.githubusercontent.com/Offbrand-Window/PlusLib/refs/heads/main/depot/stable.json
pros c apply PlusLib@0.2.1
```

## Example

After configuring wheel/IMU ports, tracking geometry and PID gains for **your** robot, and calibrating the chassis, an autonomous routine might call:

```cpp
#include "pluslib/api.hpp"

void example(pluslib::Chassis& chassis) {
    chassis.setPose(0, 0, 0);
    chassis.moveToPath({{0, 12}, {8, 24, {.maxSpeed = 45}}, {24, 36}}, 3500,
                      {.forwards = true, .maxSpeed = 80}, false);
    chassis.moveToPosePath({{24, 48, pluslib::pose::natural}, {36, 60, 90}}, 4000,
                          {.maxSpeed = 70}, false);
    chassis.moveToPoint(60, 60, 2000, {.maxSpeed = 65}, false, true);
    chassis.moveDistance(-12, 90, 1800, {.maxSpeed = 55}, false, true);
}
```

Coordinates and signed distances are in **inches**; bearings are **degrees clockwise from +Y** (90° is +X). `timeout` is milliseconds per motion, not per waypoint. Speed limits use a 0–127 motor-command scale; `false` in the async slot waits before the next call. Heading lock cannot make a tank chassis strafe: set up the correct bearing or allow the robot to align before it drives. Turns, wheel slip and sensor noise make perfect straightness impossible on hardware. Start with moderate speed, tune on your own field, and leave enough stopping distance.

### New in 0.2.1: waypoint options and natural headings

In the example above, only the approach to `(8, 24)` is capped at 45; the next leg uses the path’s 80 again. Put an options block after `x, y` in a point path or after `x, y, theta` in a pose path. Each field you omit inherits the path setting.

Use `pluslib::pose::natural` where you would normally write a heading. On a pose path it uses the surrounding route to choose a tangent. On a single `moveToPose` it faces along the approach (or opposite it when backing up); it cannot see a separate future call. See the [waypoint options](docs/tutorials/7_pure_pursuit.md#per-waypoint-parameters) and [natural heading examples](docs/tutorials/7_pure_pursuit.md#natural-headings).

### Motion behavior

| API | Unlocked | Heading lock |
| --- | --- | --- |
| `moveToPoint` | Steer toward the target while driving. | Align to the line from the current pose to the target, then drive on that bearing. |
| `moveToPose` | Follow a curved (boomerang) approach to the final pose. | Align to the travel line, drive it, then turn in place to the requested final heading. |
| `moveToPath` | Ordered polyline with curvature-based pursuit. Larger lookahead smooths corners; reduce it if the robot cuts too far inside. | Straight legs with a stationary turn between different bearings. |
| `moveToPosePath` | Smooth cubic Hermite reference through pose waypoints, with waypoint headings as tangents. Lookahead is not a guarantee of hitting intermediate headings exactly. Equal positions with different headings request a pivot. | Drive straight to each pose and turn in place to its requested heading. |
| `moveDistance` | Compute a target from the starting pose and supplied heading; use normal point steering. | Default: align to the supplied field heading, then track signed travel. Negative distance **or** `.forwards = false` selects reverse; they do not cancel each other. |

The legacy asset form `follow(path, lookahead, timeout, forwards, async, heading_lock)` also supports the trailing lock flag. In locked mode it stops/turns at each sample; use sparse intentional waypoints, not a densely sampled path, for quick straight legs.

For point/pose/path commands the default is unlocked. Set `.headingLock = true` **or** pass the trailing `true` after `async`. For `moveDistance`, explicitly pass trailing `false` and leave `.headingLock` false to opt out. In a locked segment, unequal wheel effort corrects **heading**, not cross-track displacement. A sideways shove may leave the target unreachable until timeout.

The start position is captured when the queued motion begins. Paths own their input, including an inline waypoint list passed to an async call. The chassis, drivetrain, and hardware objects must still outlive every accepted async motion. Path options include `forwards`, `maxSpeed`, `minSpeed`, `earlyExitRange` (inches), and `lookahead` (inches, default 7.5). Zero `minSpeed` favors settling; a nonzero minimum with an early-exit range trades endpoint precision for chaining. Set real timeouts and tune both angular and lateral controllers first. See [host tests and field-validation procedure](tests/host/README.md).

## Native PID gain scheduling

Tune several distances (inches) or turns (degrees) instead of one compromise PID. The library linearly interpolates P, I and D across any number of adjacent setpoints, and clamps beyond the table's ends. `MotionSetpoint` holds the selected gains for a motion phase; `ErrorMagnitude` (default) continuously selects gains by absolute error. Negative/reverse errors remain signed for PID control.

```cpp
// Example gains for syntax only. Replace them with YOUR measured gains.
pluslib::GainSchedule distanceGains(
    {
        {0, 6.0f, 0, 3.0f},
        {6, 7.0f, 0, 3.0f},
        {12, 8.0f, 0, 4.0f},
        {24, 9.0f, 0, 4.4f},
        {36, 10.0f, 0, 4.5f},
        {48, 10.5f, 0, 5.0f},
        {72, 11.0f, 0, 5.5f}
    },
    pluslib::GainScheduleMode::MotionSetpoint
);

pluslib::ControllerSettings lateral(
    8, 0, 4, 3, 0.5f, 100, 1.5f, 250, 8, distanceGains
);
// Supply your angular ControllerSettings (optionally with its own degree schedule)
// and existing drivetrain and sensors to the chassis constructor.
```

A 30-inch setpoint interpolates halfway between the 24- and 36-inch rows, producing P = 9.5, I = 0 and D = 4.45. The original P/I/D constructor arguments are used when a schedule is absent or invalid. Existing unscheduled programs retain the original PID behavior. Read the [gain-scheduling section of PID tuning](docs/tutorials/4_pid_tuning.md#optional-gain-scheduling) for more rows, choosing the operating mode, standalone PID use, angular schedules, validation, integral behavior, and a practical field-tuning checklist. This version changes public classes: update the compiled template and rebuild all consumer code rather than mixing old binary objects with new headers.

## Documentation

Start with the [PlusLib documentation site](https://offbrand-window.github.io/PlusLib/) or the [source documentation home](docs/index.md). Use the [tutorials](docs/tutorials/1_getting_started.md) to configure and tune a robot. For motion planning, see [Lateral Motion](docs/tutorials/6_lateral_motion.md), [Pure Pursuit](docs/tutorials/7_pure_pursuit.md), [Motion Chaining](docs/tutorials/8_motion_chaining.md), [PID Tuning](docs/tutorials/4_pid_tuning.md), and the [chassis API reference](docs/api/chassis.md).

## Build the library from source

In a PROS integrated terminal at the root of this repository with the ARM V5 toolchain on PATH:

```sh
pros make template
```

This builds the native ARM archive and packages it with its public headers and licenses. Do not copy this repository's firmware directory over a robot project; install the template instead. For project setup/odometry/tuning see the [PlusLib tutorials](docs/tutorials/1_getting_started.md) and the [PROS Conductor guide](https://pros.cs.purdue.edu/v5/cli/conductor.html).

## Developer tests

From the repository root, run `SANITIZE=1 python3 tests/host/run.py` for simulated motion tests and `SANITIZE=1 python3 tests/scheduler/run.py` for concurrent scheduler stress. The [consumer build check](tests/install-smoke/README.md) verifies the downloadable template in a clean V5 project. These are not a substitute for field measurements on your drivetrain.

## Attribution

An independent fork of [Liam Teale and the LemLib contributors' work](https://github.com/LemLib/LemLib/tree/v0.5.6), upstream revision `3388145e0d90ee3c7c17d7267a30ef64367df4cb`. See [LICENSE](LICENSE) (MIT) and the vendored [fmt notice](include/fmt/LICENSE). Not an official LemLib or PROS release.
