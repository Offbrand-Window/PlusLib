# Annotated main.cpp

A straightforward PlusLib starter project: robot hardware, chassis and PID configuration, odometry, and tank driver control. The Brain displays the current estimated position and heading. The comments explain what each setting does and which values to change for your own robot. There is no autonomous route or extra mechanism code.

{download}`Download main.cpp <examples/main.cpp>` · [View the source on GitHub](https://github.com/Offbrand-Window/PlusLib/blob/main/docs/examples/main.cpp)

## Setup

1. Create a separate V5 PROS practice project with kernel **4.2.1 or 4.2.2** and [install PlusLib 0.2.1](./download.md). Do not install LemLib alongside PlusLib.
2. Save the example as `src/main.cpp`, replacing the starter file. Keep the project's generated `include/main.h`.
3. Replace the motor and sensor ports, directions, dimensions, gearing and PID gains with values for your own robot. The example configuration is not a universal setup. See the [chassis configuration guide](./tutorials/2_configuration.md) for how to measure the drivetrain and tracking wheels.
4. Run `pros make` from the project directory to compile. A successful build does not verify your wiring or tune your gains. Check your hardware before supervised testing in a clear area.

## What to configure

- **Hardware:** match motor and sensor ports to the actual wiring, and make sure both drivetrain sides have the correct forward direction.
- **Chassis:** specify the wheel diameter, track width, gearing and tracking-wheel offsets. Set up independent lateral and angular PID controllers using the [PID tuning guide](./tutorials/4_pid_tuning.md).
- **Odometry:** keep the robot still while `initialize()` calibrates the chassis. The position-display task refreshes estimated X and Y (inches) and heading (degrees) every 50 ms. At 0°, pushing the robot forward by hand should increase Y; rotating clockwise should increase heading.
- **Driver control:** `opcontrol()` cancels queued chassis motions, then reads the left and right vertical joystick axes and calls tank drive every 10 ms. See the [driver-control guide](./tutorials/3_driver_control.md) for alternative drive mixes and input curves. The autonomous callback is left empty.

## Optional gain scheduling

The example includes a `linearGainSchedule` and an `angularGainSchedule`. Both are disabled by default. Tune the normal fixed PID gains first.

- Each row is `{setpoint, kP, kI, kD}`: lateral magnitudes are inches, and angular magnitudes are degrees. Choose your own measured gains instead of copying the illustrative rows.
- `MotionSetpoint` selects gains using the initial movement magnitude and holds them for that motion phase. `ErrorMagnitude` updates gains using the current absolute error. Values between adjacent rows interpolate; outside the table range, the nearest endpoint is used.
- To enable either table, uncomment its last-argument line (including the leading comma) in the corresponding `ControllerSettings` declaration. To disable it again, comment out that entire line. The fixed PID coefficients remain the fallback.

These gains are used by the chassis motion controllers, not the direct joystick tank loop shown here. See [PID Tuning](./tutorials/4_pid_tuning.md#optional-gain-scheduling), [Lateral Motion](./tutorials/6_lateral_motion.md), and [Pure Pursuit](./tutorials/7_pure_pursuit.md) for details.

## Connect and tune with PlusTune

[Download PlusTune](https://github.com/Offbrand-Window/PlusTune/releases/latest) for Apple silicon Mac, Windows x64 or Linux x64.

1. Follow the [telemetry guide](https://offbrand-window.github.io/PlusTune/telemetry.html) to configure a separate supervised PROS practice logger (not this `main.cpp`). Connect your computer by USB data cable to the paired V5 Controller or directly to the Brain. Live capture requires Python 3 and PROS CLI.
2. Capture and fit your robot's response, or import a saved CSV. Tune Drive (inches) and Turn (degrees) separately. Choose fixed PID or a schedule mode and compare predicted responses in the [tuning workbench](https://offbrand-window.github.io/PlusTune/tuning.html).
3. Export C++. For fixed PID, replace the first three coefficients of the corresponding controller settings. For scheduling, replace that table's rows and mode, then uncomment its final argument. Keep your verified windup, exit tolerances and slew; these are not tuned automatically. The simulator assumes 10 ms PID updates, a 3-unit integral windup range, sign-flip reset and zero slew. If your settings differ, see the [compatibility guide](https://offbrand-window.github.io/PlusTune/compatibility.html) and validate on hardware.

PlusTune provides model-based suggestions, not hardware-verified gains. It does not automatically start robot motion, upload firmware, or edit your code. Keep the original gains and validate new ones in supervised practice. Physical USB/Brain capture has not yet been verified. See [PlusTune documentation](https://offbrand-window.github.io/PlusTune/).

## Complete source

The code listing and download come from the same file. The copy button copies the entire file, including its comments.

```{literalinclude} examples/main.cpp
:language: cpp
```
