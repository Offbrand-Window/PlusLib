# Annotated main.cpp

Use this file to learn how a V5 PROS project fits together: hardware declarations feed a chassis, a chassis runs one motion at a time, and PID settings determine how the robot responds. The comments explain which values come from your robot and which settings you can leave at their defaults. This is a practice reference, not a competition program.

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

| Start with | What to learn |
| --- | --- |
| Hardware and odometry | A smart port identifies a device; a wheel diameter, gear ratio and sensor offset describe what its reading means. Follow [chassis configuration](./tutorials/2_configuration.md) for measurement and sign conventions. |
| Controllers | Start with fixed lateral and angular gains. Read [PID tuning](./tutorials/4_pid_tuning.md) before adding [gain scheduling](./gain-scheduling.md). The numbers in the example are not tuned for your robot. |
| Motion examples | A point gives a destination, a pose adds a heading, and a distance is relative to the starting position. See [paths, heading lock and distance](./pluslib-motions.md) for the tradeoffs. Distances are in inches and motion timeouts in milliseconds. |
| PROS callbacks and testing | Read when each function runs and which calls can command the motors. Use a spare practice slot and a clear area for supervised tests. Try one short movement at low speed before considering a path. |

## Complete source

The listing and download come from the same file. The copy button copies the code and its comments.

```{literalinclude} examples/main.cpp
:language: cpp
```
