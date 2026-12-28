# Advanced autonomy and drive replay

PlusLib 0.4.0 is a source build. Your existing Boomerang, Pure Pursuit, Hermite and PID calls still work. Each feature below is optional. Start with a short route, accurate odometry and a measured track width. Keep enough room to stop.

## Install the V5 template

Run `pros make template` at the repository root or use a compiled 0.4.0 ZIP. Back up the robot project. Remove LemLib if present because it shares symbols with PlusLib. In a PROS 4.2.1 or 4.2.2 robot project, install the whole template and rebuild. Public class layouts changed.

```sh
pros c fetch "/path/to/PlusLib@0.4.0.zip"
pros c apply PlusLib@0.4.0
pros make clean
pros make
```

The PC viewer and fitter are in the repository's `tools/` directory. They stay off the V5. The published release and stable depot are unchanged.

## Plan a corner and track it with RAMSETE

This example assumes the robot starts at (0, 0) facing +Y. Supply your actual field coordinates, clockwise headings in degrees and drivetrain track width in inches. Calibrate and set the initial pose before driving. The trajectory never resets it. The sample uses the simulator's 12-inch track width.

```cpp
#include "main.h"
#include "pluslib/api.hpp"

pluslib::MotionResult driveCorner(pluslib::Chassis& chassis) {
    auto route = pluslib::Trajectory::plan(
        {{0, 0, 0}, {0, 34, 0}, {12, 46, 90}, {48, 46, 90}}, 12,
        {.speed = 42, .acceleration = 60, .braking = 45, .lateralAcceleration = 16});
    if (route.duration() <= 0) return pluslib::MotionResult::Invalid;
    return chassis.followTrajectory(route, 6500, {.maxCommand = 120});
}
```

Call `driveCorner(chassis)` from autonomous. Only advance to an action that requires arrival when the return value is `pluslib::MotionResult::Reached`. The default finish requires 100 ms within both 1 inch and 3 degrees. A large sideways miss at rest can time out. Stop and handle the failed step in your routine.

- The planner samples cubic Hermite segments. It limits speed by curvature, lateral acceleration and outer wheel speed, then works backward from each slowdown and forward from each acceleration. The endpoints have zero speed. Limits use in/s and in/s². `duration()` and `sample(t)` use seconds. The motion timeout uses milliseconds.
- Include the start and at least one destination. Use `.reverse = true` for an entire backward route, keeping robot headings pointed along the nose. Split pivots, stops and direction changes into separate motions. Empty, degenerate or oversized paths return an empty profile. The limits are 256 poses and 4096 samples. Generate large profiles before autonomous.
- RAMSETE uses the robot's pose error to adjust forward and angular speeds every control cycle. The defaults are `b = 2` in inverse square metres and `zeta = 0.7`. Each side gets its own `RamseteConfig::left` or `right` wheel gains. Commands are scaled together to fit `maxCommand` in the PROS range 1–127. A low cap can make the planned speed impossible.
- Tune the speed model first. The wheel command is static friction `kS × sign(v)`, velocity `kV × v`, acceleration `kA × a` and feedback `kP × (v − measured speed)` added together. The default `kV = 127/52` assumes 52 in/s at full output. Measure each side at several steady speeds and fit intercept and slope. Start with `kS = kA = 0`. Estimate acceleration compensation from accelerating runs only after steady speeds track well. Feedback uses body travel and turn to estimate wheel speed, so slipping can bias it.
- A fourth argument of `true` to `followTrajectory` requests async execution. The call waits for its turn in the queue and can return `Running`. Use `waitUntilDone()` and `lastMotionResult()` before queuing another action if you need that outcome. For existing motion behavior, keep calling the existing motion APIs.

## Handle interference

Configure the guard only while idle. This example stops the motors for 150 ms after a 250 ms stall and retries once within the original timeout. The timed follower resumes from the beginning of the stalled interval. No reverse maneuver is issued.

```cpp
bool enableRecovery(pluslib::Chassis& chassis) {
    return chassis.setStallPolicy({.windowMs = 250, .retryPauseMs = 150});
}
```

The defaults require at least 38 command units on either side with less than 0.35 inch of travel and less than 3 degrees of turn for the window. Set `retryPauseMs` to zero for stop-only detection. Call `chassis.setStallPolicy({})` to disable it. Check the returned boolean. Wheel spin can look like forward motion with drive encoders alone. A robot intentionally pushing a load may trigger the guard. Tune on your own surface.

A persistent blockage yields `Stalled`. Other outcomes include `TimedOut`, `ModeChanged` and `Canceled`. Existing motions can report `Finished`, which includes intentional early exits. Unlocked Boomerang reports `MissedPose` for a normal finish outside its configured lateral tolerance. The guard applies to each dispatched motion. It does not cancel later queued jobs. Check the outcome before scheduling dependent moves.

For an active async move, `chassis.waitForTravel(6)` returns true if it reaches the travel checkpoint. It returns false if the motion ends short or no job is available. Translation uses cumulative odometry travel in inches. A turn uses the magnitude of the change in unwrapped heading in degrees. Legacy `waitUntil` uses the same measurement. Correcting the field pose no longer advances the checkpoint.

## Select wall sensors and recover a lost position

First follow the [wall sensor setup](./distance-sensors.md) and call `enableWallLocalization` with your own ports, offsets and measured walls. Bits 0 through 3 of `setWallSensorMask` select slots in configuration order. For example, `0b0011` uses the first two slots. Exclude beams that may hit mechanisms, objects or other robots. A zero mask pauses updates from all beams while keeping filter state. Use `0b1111` to restore all configured slots or `disableWallLocalization()` to stop ranging.

Inspect `pluslib::getWallStats()` for the installed active mask, per-slot accepted and rejected counts and EKF standard deviations `sigmaX`, `sigmaY` (inches) and `sigmaHeading` (degrees). Negative values mean unavailable. Small deviations express the model's confidence. Incorrect mounts and consistent obstructions can still produce a wrong pose.

For larger drift, stop in sight of two perpendicular walls with a trusted heading. This example assumes the first two slots see those walls. It leaves those slots selected. Call it only where those sight lines are known to be clear.

```cpp
bool recoverAtCorner() {
    if (!pluslib::setWallSensorMask(0b0011) || !pluslib::startRelocalization(12)) return false;
    const auto start = pros::millis();
    while (pros::millis() - start < 1200) {
        const auto fix = pluslib::getRelocalization();
        if (!fix.active) break;
        if (fix.ready && pluslib::applyRelocalization()) return true;
        pros::delay(10);
    }
    pluslib::cancelRelocalization();
    return false;
}
```

The local Monte Carlo search starts with 256 candidate positions within ±12 inches on each axis here (allowed radius 2–24). It scores wall ranges, resamples candidates and requires repeated consistent readings with low radial RMS spread. Inspect `fix.x`, `fix.y` and `fix.spread` before accepting if you have a tighter field constraint. Normal wall corrections continue. The search itself changes position only on explicit application, which preserves heading and resets covariance. Changing the mask, moving over 0.25 inch or turning over 1 degree ends the search. A fix expires after one configured sample period or 250 ms, whichever is shorter. This method cannot recover an unknown heading or resolve a field-wide ambiguity.

## Record and replay a run

Call this once from `initialize()` to record motion commands and estimated pose. Keep file I/O out of control tasks.

```cpp
void startDriveLog() {
    pluslib::enableTelemetry();
    static pros::Task writer([] {
        bool header = true;
        while (true) {
            pluslib::writeTelemetry(stdout, 32, header);
            header = false;
            std::fflush(stdout);
            pros::delay(100);
        }
    }, TASK_PRIORITY_DEFAULT - 1);
}
```

Use one consumer. The buffer holds 256 frames and overwrites the oldest on overflow. Check `pluslib::droppedTelemetry()`. Call `pluslib::enableTelemetry(false)` to stop capture and let the writer drain. Enabling again clears the buffer and counter. For SD logging, open a new file under `/usd/`, check for a null stream, and pass that stream to the writer. Flush and close after the writer has stopped.

With a connected V5, run `pros terminal --no-banner --output run.csv`. In a second terminal in the same directory run the bridge using the path to the repository's Python script. Python 3 uses only its standard library.

```sh
python3 tools/telemetry.py run.csv
```

Open [the local viewer](http://127.0.0.1:8765/) and click **Live**. It polls the latest 1 MB of complete lines, including only frames already flushed to disk. Stop the bridge with Ctrl+C. For offline use, open `tools/replay.html` directly and choose **Open CSV**. Select a motion, scrub the timeline or play at different speeds. The green line is the robot's estimated pose. The dashed path comes from a timed trajectory. Measure actual endpoint error independently on the field.

## Fit the simulator

Record several starts, stops, turns and steady runs with no interference. Use a fresh CSV per boot. Enter the measured track width in inches. Run the following from the repository root with a C++23 compiler available.

```sh
python3 tools/telemetry.py run.csv --width 12 --fit robot.profile
PLUSLIB_PROFILE="$PWD/robot.profile" SANITIZE=1 python3 tests/host/run.py
```

The fitter estimates a shared first-order motor delay between 0 and 250 ms and separate wheel speed multipliers relative to 52 in/s. It uses forward and angular travel before field corrections. It needs at least 30 usable intervals and both wheels driven. The four profile numbers are delay in seconds, left gain, right gain and track width. The host suite runs an additional corner with those parameters and reports its endpoint error. A high wheel RMS error or a delay at the search boundary warrants reviewing timestamps, geometry, slip and model fit. This profile affects the simulator only.

To see the built-in simulated corner without hardware, run `PLUSLIB_TRACE="$PWD/corner.csv" python3 tests/host/run.py` and open the resulting file in the viewer. Choose a new output filename because the test overwrites it.

Compare the same route with your old routine and the new follower over repeated runs. Record median time, worst measured endpoint error and completion rate. Increase speed only while those measurements stay within your scoring tolerance.
