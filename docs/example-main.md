# Annotated main.cpp

A straightforward PlusLib starter project: robot hardware, chassis and PID configuration, odometry, and tank driver control. The Brain displays the current estimated position and heading. The comments explain what each setting does and which values to change for your own robot. There is no autonomous route or extra mechanism code.

{download}`Download main.cpp <examples/main.cpp>` · [View the source on GitHub](https://github.com/Offbrand-Window/PlusLib/blob/main/docs/examples/main.cpp)

## Setup

1. Create a separate V5 PROS practice project with kernel **4.2.1 or 4.2.2** and [install PlusLib 0.2.0](./download.md). Do not install LemLib alongside PlusLib.
2. Save the example as `src/main.cpp`, replacing the starter file. Keep the project's generated `include/main.h`.
3. Replace the motor and sensor ports, directions, dimensions, gearing and PID gains with values for your own robot. The example configuration is not a universal setup. See the [chassis configuration guide](./tutorials/2_configuration.md) for how to measure the drivetrain and tracking wheels.
4. Run `pros make` from the project directory to compile. A successful build does not verify your wiring or tune your gains. Check your hardware before supervised testing in a clear area.

## What to configure

- **Hardware:** match motor and sensor ports to the actual wiring, and make sure both drivetrain sides have the correct forward direction.
- **Chassis:** specify the wheel diameter, track width, gearing and tracking-wheel offsets. Set up independent lateral and angular PID controllers using the [PID tuning guide](./tutorials/4_pid_tuning.md).
- **Odometry:** keep the robot still while `initialize()` calibrates the chassis. The position-display task refreshes estimated X and Y (inches) and heading (degrees) every 50 ms. At 0°, pushing the robot forward by hand should increase Y; rotating clockwise should increase heading.
- **Driver control:** `opcontrol()` cancels queued chassis motions, then reads the left and right vertical joystick axes and calls tank drive every 10 ms. See the [driver-control guide](./tutorials/3_driver_control.md) for alternative drive mixes and input curves. The autonomous callback is left empty.

The [motion](./pluslib-motions.md) and [gain-scheduling](./gain-scheduling.md) tutorials explain the additional PlusLib APIs separately.

## Complete source

The code listing and download come from the same file. The copy button copies the entire file, including its comments.

```{literalinclude} examples/main.cpp
:language: cpp
```
