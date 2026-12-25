# Annotated main.cpp

This is a complete, annotated `main.cpp` organized like a V5 PROS project. Hardware and chassis configuration come first, followed by separate practice motion functions, driver-control examples and the PROS callbacks. Comments show which values to replace and why. This is a practice reference, not a competition program.

{download}`Download main.cpp <examples/main.cpp>` · [View the source on GitHub](https://github.com/Offbrand-Window/PlusLib/blob/main/docs/examples/main.cpp)

## Build it in a practice project

1. Create a **separate V5 PROS project**. Install [PlusLib 0.2.0](./download.md) there. PROS **4.2.1 and 4.2.2** both work; you do not need to downgrade a 4.2.2 project. Do not install LemLib alongside PlusLib.
2. Save the download as **`src/main.cpp`**, replacing only the fresh project's starter file. Leave the generated `include/main.h` in place. Do not paste the example below an existing `initialize()` or `opcontrol()`: a PROS project needs only one definition of each callback.
3. In the project directory (the one containing `project.pros`), run **`pros make`**. This builds the program; it does **not** upload to a Brain or move a robot. If the compiler cannot find `pluslib/api.hpp`, check that you applied the compiled PlusLib template in this same project.
4. Before any physical test, map the ports and motor directions to your wiring, measure your drivetrain, and choose the sensors you actually have. Leave the example disarmed while making those edits. A successful build cannot verify a port number, wheel size, sensor direction or gain value.

## From dry run to one supervised movement

- **Dry run:** Leave `kHardwareConfigured` and `kEnableMotion` false. If you run this build in a spare practice slot, the PROS terminal prints four example sensor positions and calculated commands. Those numbers are not sent to any motor.
- **Odometry only:** After editing the hardware configuration, set only `kHardwareConfigured = true`, rebuild and upload to the practice slot. Keep the robot still during IMU calibration. At heading 0°, pushing it forward by hand should increase Y; rotating clockwise should increase heading. If a value is wrong, fix the configuration before trying motion.
- **One movement:** For a supervised, off-field test, start with `kTest = Test::forward` (six inches) and leave `kScheduleGains` false. Once hardware, pose and clear space are verified, set `kEnableMotion = true`, rebuild, and place the robot at the marked origin facing +Y. In driver control, release **A**, then press and hold it to run the selected test. Release **A** or press **B** to request a stop; keep the Brain's stop control within reach. Return the robot to the start mark before each new test. A timeout does not prove it reached the target.

## Read the file in this order

| Section in the file | What to learn |
| --- | --- |
| PRACTICE SETTINGS | Choose your exercise and enable hardware only after configuring it. Leave motion disabled until you have checked odometry. |
| ROBOT CONFIGURATION | `RobotHardware` contains the motors, controller and sensors. Motor port signs set direction; gearing determines wheel RPM. Replace every example value with your own measured configuration. |
| CHASSIS CONFIGURATION | `ChassisConfig` defines the drivetrain, odometry, PID settings, drive curves and chassis. See [chassis configuration](./tutorials/2_configuration.md) and [fixed PID tuning](./tutorials/4_pid_tuning.md). Later, try [optional gain scheduling](./gain-scheduling.md) when different travel magnitudes need different gains. |
| PRACTICE MOTIONS | Each motion has its own exercise function. Select one using `kTest`. See [paths, heading lock and distance](./pluslib-motions.md) for motion parameters, coordinates and units. Do not run the exercises as a competition route. |
| STANDALONE MECHANISM PID | Calculates example PID outputs without driving a motor. A mechanism needs its own sensor, units, gains and output limits. |
| SHARED MOTION SAFETY | Explains the common permission checks, cancellation and waiting for a motion to finish. |
| PROS INITIALIZATION AND LIFECYCLE | Calibration, initialization and disable callbacks. The autonomous callback is deliberately empty. |
| DRIVER CONTROL HELPERS and DRIVER CONTROL | The helper examples show alternative joystick mixes; the actual driver callback monitors the hold-to-run practice controls. |

## Organize a larger practice project

The download keeps all definitions in one file. That makes it easy to paste into a fresh project and build without copying other files. If your own practice project grows, you can separate hardware configuration, motion exercises and driver helpers into source files. A useful arrangement is:

- `include/robot_config.hpp` and `src/robot_config.cpp`: move the hardware and chassis types plus the accessor declaration into the header, and keep the accessor implementation in the source file. Preserve lazy construction of the single `PracticeRobot` instance, only after the configuration gate. Construct motors and sensors before the chassis; all must outlive its active and queued motions.
- `include/practice_motions.hpp` and `src/practice_motions.cpp`: put callable test-function declarations in the header and their bodies in the source file. Pass the configured chassis by reference when needed.
- `src/main.cpp`: keep exactly one definition of each PROS callback. Keep the deliberate hardware-enable and motion-enable gates and the stop/join logic in the caller, not hidden inside a movement recipe.

When moving definitions between files, use include guards or `#pragma once` in new headers. Move shared types out of the anonymous namespace into a named namespace so different source files refer to the same types. Settings read by more than one source file can use `inline constexpr` values in a configuration header rather than separate copies. A shared global needs **one** actual definition, with an `extern` declaration in its header if other files need it. Do not copy a second motor or chassis object or redefine the callbacks. Rebuild after each move. The existing generated `main.h` can remain in place.

## Complete source

The listing and download come from the same file. The copy button copies the code and its comments.

```{literalinclude} examples/main.cpp
:language: cpp
```
