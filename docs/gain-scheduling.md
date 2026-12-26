# Gain scheduling: tune PID at more than one distance or angle

For setup and tuning in order, start with [Configuration](tutorials/2_configuration.md) and [PID Tuning](tutorials/4_pid_tuning.md#optional-gain-scheduling). This page collects the detailed gain-scheduling behavior in one place.

**New in PlusLib 0.2.0.** Gain scheduling is an optional way to select the P, I and D coefficients of a PID controller from a table. You can use as many measured setpoints as your robot needs. If your current gains already work, leave scheduling disabled.

## Why use a table?

Suppose you tune a tank drive to travel 12 inches. The same controller must also drive 60 inches, often with more time at maximum power and more momentum as it approaches the target. A single set of gains might work well in both cases, but it might not. The same is true for a 15° correction versus a 135° turn. The schedule lets you establish gains at several operating points and gradually transition between them.

The **setpoint column is a magnitude**, not a field coordinate, a speed command, a robot heading or a motor voltage. A lateral schedule uses inches; an angular schedule uses degrees. In particular, `moveToPoint(48, 48, ...)` does not select a lateral setpoint of 48: the controller uses distance relative to the actual starting robot pose.

A schedule is not a new controller, and it is not an autotuner. It does not change your odometry, exit conditions, lookahead, motor cap, slew rate, or integral windup range. The normal PID algorithm still determines the motor request using the chosen gains.

## Quick start: many lateral setpoints

Install PlusLib 0.2.0 or later, include its API, and construct your schedule as a list of rows in the order **{setpoint, kP, kI, kD}**.

```cpp
#include "pluslib/api.hpp"

// Illustrative table ONLY; replace with gains measured on your own drivetrain.
// Begin with your existing known-good gains at every knot if unsure.
pluslib::GainSchedule lateralSchedule(
    {
        { 0.0f,  6.0f, 0.0f, 3.0f},
        { 6.0f,  7.0f, 0.0f, 3.0f},
        {12.0f,  8.0f, 0.0f, 4.0f},
        {18.0f,  8.5f, 0.0f, 4.2f},
        {24.0f,  9.0f, 0.0f, 4.4f},
        {36.0f, 10.0f, 0.0f, 4.5f},
        {48.0f, 10.5f, 0.0f, 5.0f},
        {72.0f, 11.0f, 0.0f, 5.5f}
    },
    pluslib::GainScheduleMode::MotionSetpoint
);
```

The rows are called **knots**. With eight knots there are seven interpolation intervals. There is no need to define a new case for 25, 26, 27 inches, etc.; the library calculates the values between the adjacent knots.

These numbers demonstrate the syntax, not a recommended direction for changing gains. A real robot may need *smaller* gains at greater distances, or different derivatives, depending on gearing, friction, battery, payload and motor limits. Always begin with your verified gains.

## The two modes

Both modes use the same rule for interpolation. What differs is the number passed to that rule during motion.

| Mode | Schedule key | Behavior |
| --- | --- | --- |
| `MotionSetpoint` | Magnitude selected when a motion phase starts | Keeps the corresponding gains for that phase, including braking and settling. Good starting choice if you tune separately at 12, 24, 36 and 48 inches. |
| `ErrorMagnitude` (default) | Current absolute PID error at every update | Gains change continuously as error changes. A 48-inch error can move through 36, 24, 12 and 6-inch intervals on the way to zero. |

For a straight 31-inch translation, the fixed mode uses interpolated gains for a 31-inch move throughout the distance phase. The dynamic mode may start near that same gain but gradually use smaller-error rows during the stop. Reverse translation uses the same **magnitude** as a forward translation of equal size; the PID receives the original signed error, so the output direction is still correct. Similarly, symmetric 45° clockwise and counterclockwise turns use the same gain row (though directed turns that travel different angular distances use different keys).

The angular PID may see a steering error or a turning error, depending on the algorithm. An angular schedule must use degrees, not radians.

### What does “motion phase” mean?

PlusLib samples the relevant setpoint at execution, not when an asynchronous movement is submitted. This matters when previous motions change the actual starting pose.

- **Lateral:** ordinary `moveToPoint`, `moveToPose` and unlocked `moveDistance` use the initial geometric distance to the target, in inches. Each pure-pursuit run uses its complete path length; a heading-locked route uses the length of the individual straight leg. These are fixed anchors in `MotionSetpoint` mode, not changing carrot distances.
- **Angular:** ordinary turn/swing motions use the magnitude of the requested rotation; a directed turn uses the actual clockwise/counterclockwise rotation, not an unrelated field heading. PID steering in the open point/pose controllers chooses its anchor from the initial steering error. In a straight locked leg, the alignment and final pivot each choose their own turning magnitude, while heading hold uses zero as its fixed anchor. If a path requires an explicit pivot, it has its own angular phase.
- **Dynamic mode:** all active PID phases use the instantaneous absolute error regardless of the fixed anchors supplied by the chassis.
- The legacy asset-based `follow(...)` without heading lock follows the velocity profile stored in the path asset (it does not use the chassis PIDs in that pursuit loop). Changing the lateral table does not retune that velocity profile. Coordinate-list pursuit and locked straight motions do use PID; in the coordinate pursuit translation the lateral PID sees the remaining route/endpoint error. Geometric curvature controls wheel ratio during pure pursuit, with the angular PID used for realignment rather than continuously steering by angle.

This is not a promise that a chassis can execute an arbitrary body heading while moving along a tangent: differential-drive kinematics still apply.

## How the interpolation works

Assume adjacent rows have setpoints `s0` and `s1`. For a magnitude `s` between them:

```text
t = (s - s0) / (s1 - s0)
kP = kP0 + t * (kP1 - kP0)
kI = kI0 + t * (kI1 - kI0)
kD = kD0 + t * (kD1 - kD0)
```

For the table above, a 30-inch magnitude is halfway between 24 and 36:

```text
t = (30 - 24) / (36 - 24) = 0.5

kP = 9.0 + 0.5 * (10.0 - 9.0) = 9.5
kI = 0.0
kD = 4.4 + 0.5 * (4.5 - 4.4) = 4.45
```

At a knot the result is exactly the knot's gains (within floating-point precision). With a magnitude below the first row, use the first row. Above the final row, use the final row. **There is no extrapolation past the endpoints.** A one-row schedule selects the same gains everywhere. Rows are sorted by setpoint on construction, so their textual order is unimportant, though ascending order is easiest to read.

Use `schedule.gainsAt(magnitude, fallback)` to inspect a schedule yourself:

```cpp
#include <cstdio>
const pluslib::PIDGains fallback{8.0f, 0.0f, 4.0f};
if (lateralSchedule.valid() && !lateralSchedule.empty()) {
    auto g30 = lateralSchedule.gainsAt(30.0f, fallback);
    std::printf("P=%f I=%f D=%f\n", g30.kP, g30.kI, g30.kD);
}
```

The API computes the absolute value of a finite query automatically, so `gainsAt(-30, fallback)` equals `gainsAt(30, fallback)`. The schedule itself is still addressed by nonnegative magnitudes.

## Chassis setup: independent lateral and angular schedules

Attach a schedule to each `ControllerSettings` using the final constructor argument. You do not have to modify your motor or sensor configuration. Each controller may use either mode, or leave scheduling disabled.

```cpp
pluslib::ControllerSettings lateral(
    8.0f, 0.0f, 4.0f, // ordinary P, I, D: used if scheduling is empty or invalid
    3.0f,            // integral windup range, inches
    0.5f, 100,       // small error, and time in range (ms)
    1.5f, 250,       // large error, and time in range (ms)
    8.0f,            // slew
    lateralSchedule
);

// Illustration only. Angular setpoints and tolerances are in degrees.
pluslib::GainSchedule angularSchedule(
    {
        {  0.0f, 2.0f, 0.0f, 4.0f},
        { 15.0f, 2.3f, 0.0f, 4.5f},
        { 30.0f, 2.5f, 0.0f, 5.0f},
        { 45.0f, 2.7f, 0.0f, 5.2f},
        { 90.0f, 3.0f, 0.0f, 5.5f},
        {135.0f, 3.2f, 0.0f, 6.0f},
        {180.0f, 3.5f, 0.0f, 6.5f},
        {270.0f, 3.5f, 0.0f, 6.5f},
        {360.0f, 3.5f, 0.0f, 6.5f}
    },
    pluslib::GainScheduleMode::ErrorMagnitude
);

pluslib::ControllerSettings angular(
    2.5f, 0.0f, 5.0f,
    3.0f,
    1.0f, 100,
    3.0f, 250,
    8.0f,
    angularSchedule
);

// Existing dimensions, motor groups and odometry sensor configuration stay unchanged:
pluslib::Chassis chassis(drivetrain, lateral, angular, sensors);
```

Here `drivetrain` and `sensors` are the objects you set up for your own robot (see [configuration](tutorials/2_configuration.md)). This is a replacement for the two controller-settings objects and chassis construction in an existing tuned project, not a standalone robot program or a required set of gains.

Once configured, autonomous calls use the schedule automatically:

```cpp
void auton_exercise() {
    // Test in an open area, stop between each move, and use conservative speed caps.
    chassis.moveDistance(12, 0, 3000, {.maxSpeed = 45}, false, true);
    chassis.moveDistance(24, 0, 4000, {.maxSpeed = 45}, false, true);
    chassis.moveDistance(-36, 0, 5000, {.maxSpeed = 45}, false, true);
    chassis.turnToHeading(45, 3000, {.maxSpeed = 35}, false);
    chassis.turnToHeading(135, 3000, {.maxSpeed = 35}, false);
}
```

Changing the original P/I/D constructor arguments is still useful: they are the fallback when a schedule is disabled, and a known-good baseline. Changing a separate `ControllerSettings` object after construction is not a way to replace the chassis PID's schedule. The chassis copies settings into its controllers.

## Standalone PID

You can also schedule a regular PID for your own non-chassis mechanism or controller. Supply a schedule as the sixth constructor argument:

```cpp
pluslib::GainSchedule dynamicSchedule(
    {{0, 1, 0, 0.5f}, {10, 2, 0, 0.7f}, {25, 3, 0, 0.9f}},
    pluslib::GainScheduleMode::ErrorMagnitude
);
pluslib::PID positionPid(2, 0, 0.7f, 5, true, dynamicSchedule);

void updateMechanism(float target, float measured) {
    const float error = target - measured;
    const float command = positionPid.update(error);
    // Apply your mechanism's normal output limit and safety stops.
    // A custom PID call does not automatically limit output to -127...127.
    (void)command;
}
```

Use a consistent update rate. PlusLib accumulates integral error and calculates the change in error once per update; it does not scale either term by elapsed seconds. Chassis control loops typically run at ~10 ms intervals. Do not copy coefficients tuned for a different update rate without testing.

For a custom **fixed-setpoint** PID, explicitly choose the anchor when commanding a new motion:

```cpp
pluslib::GainSchedule fixedSchedule(
    {{0, 1, 0, 0.5f}, {10, 2, 0, 0.7f}, {25, 3, 0, 0.9f}},
    pluslib::GainScheduleMode::MotionSetpoint
);
pluslib::PID fixedPid(2, 0, 0.7f, 5, true, fixedSchedule);

void beginMove(float target, float measured) {
    fixedPid.reset(target - measured); // resets PID; anchors abs(initial delta)
}

float updateMove(float target, float measured) {
    return fixedPid.update(target - measured);
}
```

`reset()` without an explicit setpoint clears the fixed anchor; the first finite error on the next update supplies it. `reset(initialDelta)` resets state and explicitly sets the magnitude. `setMotionSetpoint(initialDelta)` changes the fixed anchor without resetting PID history. Use it only when deliberately changing the operating point; switching P/D coefficients can change the output abruptly. In dynamic mode the instantaneous error determines gain selection regardless of a supplied fixed anchor.

### Replace or disable a schedule

```cpp
// Do this when no motion is active.
chassis.waitUntilDone();
chassis.lateralPID.setGainSchedule(lateralSchedule);
chassis.angularPID.setGainSchedule(angularSchedule);

// Revert the angular controller to its original fixed P, I, D:
chassis.angularPID.setGainSchedule(pluslib::GainSchedule{});
```

`setGainSchedule()` resets PID state. `getGainSchedule()` exposes the current table for inspection. Schedule replacement and direct PID access are **not** synchronization primitives; change gains only while your controller is inactive. Avoid editing chassis PID state from a concurrent PROS task.

## Validation and integral behavior

If a schedule is empty it is disabled. If any setpoint is negative, duplicate, or non-finite, or any gain is non-finite, the entire schedule is invalid; PlusLib falls back to the original P/I/D. No partial table is silently used. Check `valid()` before enabling a new schedule. Zero is a legal setpoint.

For scheduled operation the integral contribution accumulates each update using that update's kI-weighted error. A change to kI does not retroactively re-scale the whole accumulated history (setting a scheduled kI to zero does not by itself erase prior integral contribution). The usual windup range and sign-flip behavior still apply. Reset the controller when starting a fresh motion or changing schedules. Interpolation avoids hard jumps between gain rows but cannot guarantee perfectly smooth motor output; clipping, discrete derivatives, kP changes, path steering and disturbances can still produce abrupt changes. With no active schedule, PlusLib uses the fixed P, I and D gains you supplied.

## Tune with PlusTune

[PlusTune](https://offbrand-window.github.io/PlusTune/) can fit a robot response model from telemetry and search both fixed and gain-scheduled PID coefficients. Use its [telemetry setup guide](https://offbrand-window.github.io/PlusTune/telemetry.html) for the separate PROS practice logger and wired controller connection. The [annotated main.cpp](./example-main.md#connect-and-tune-with-plustune) explains how to apply the C++ export to the example's optional schedules. The app suggests gains from a model; it does not automatically edit your project or deploy them to the robot. Compare against measured practice runs before adopting any candidate.

## A practical VEX tuning sequence

1. **Set up accurately.** Calibrate IMU and odometry, verify wheel diameters, motor directions, gear ratios and tracking geometry. Test movement in both directions with your robot in a safe open space.
2. **Tune a conventional baseline.** Start with your original PID and realistic maximum speeds, windup and exit tolerances. Use the [PID tuning tutorial](tutorials/4_pid_tuning.md). Begin with kI = 0 unless you have a measured reason to introduce integral.
3. **Choose meaningful setpoints.** Start with perhaps 6, 12, 24, 36, 48, and 72 inches and 15°, 30°, 45°, 90°, 135°, 180°. Use the ranges your actual autonomous routine needs; add more points near transitions where measured behavior changes.
4. **Measure a fixed schedule first.** Repeat each test several times under the same setup. Compare measured position error, heading error, settling time, overshoot, and timeout frequency. Tune each knot in small increments, leaving adjacent values similar enough for stable interpolation. Retest all interpolated distances/angles, not just the knots.
5. **Try dynamic error scheduling only if useful.** Smaller-error gains can help settling, but they can also make a once-stable controller oscillate. Compare the dynamic version directly against your established fixed table. Use small incremental changes; don't assume higher error always needs higher gains.
6. **Test voltage and load variation.** Check reverse motion, several battery levels and typical payloads, on the actual competition surface. A table indexed by error magnitude does not directly compensate for changes to motor torque, mass, traction or battery voltage.
7. **Integrate at low speed before increasing caps.** Check [PlusLib motions](pluslib-motions.md) with a single waypoint, then several. Keep every timeout realistic, test the stopping distances and pivots, and do not remove your robot's safety controls.
8. **Keep the simplest table that works.** Interpolation is cheap, but more rows are not automatically more accurate. Keep the old tuned gains as fallback. Run tests again after mechanical changes.

PlusLib's automated tests validate interpolation and simulated control behavior. They are not measurements of your robot's field repeatability or settling time.
