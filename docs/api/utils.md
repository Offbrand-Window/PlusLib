# PlusLib utilities

## Timer

```{doxygenclass} lemlib::Timer
:members:
```

## PID

Use `pluslib::PID` when a mechanism, such as an arm, runs its own control loop. Give `update` the signed error (target minus measured position), then use its returned output in your mechanism code. The PID does not read an encoder, send a motor command or determine when you should stop.

```cpp
pluslib::PID arm(2, 0, 0.7f);  // fixed kP, kI, kD
arm.reset();                   // once at the start of a new move
float output = arm.update(15); // one control tick: 15 units below the target
```

### Gain schedules

Each `GainPoint` row is `{magnitude, kP, kI, kD}`. Pick the mode according to **when** you want the gains to change:

| Mode | Lookup key |
| --- | --- |
| `GainScheduleMode::MotionSetpoint` | Initial size of a move or phase. Holds those gains as error decreases. |
| `GainScheduleMode::ErrorMagnitude` (default) | Absolute value of the current error, recomputed on every update. |

```cpp
// Example angle-based arm tuning, not universal gains.
pluslib::GainSchedule angles({
    {10, 2, 0, 0.5f},
    {30, 4, 0, 0.9f}
}, pluslib::GainScheduleMode::MotionSetpoint);

pluslib::PID arm(2, 0, 0.5f, 0, false, angles);
arm.reset(20);                  // new move: 20 degrees of planned travel
float output = arm.update(15);  // current error is +15 degrees
```

Twenty degrees is halfway between the rows, so this move uses gains `{3, 0, 0.7}` even as the error shrinks. In `ErrorMagnitude` mode the same 15° error would use `{2.5, 0, 0.6}`. The PID output still uses the **signed** error. Use the same units for each row and the movement you pass to the controller.

Pass a table as the sixth `PID` constructor argument, or call `setGainSchedule(table)` while idle; replacing the table resets controller state. Omit the table or call `setGainSchedule({})` to use the original fixed gains. Call `reset(movementMagnitude)` once per new move, **not** on every control tick. With `MotionSetpoint`, a bare `reset()` causes the next finite error magnitude to be latched instead. Chassis PIDs do this automatically: pass the optional table to [ControllerSettings](chassis.md#controller-settings-and-optional-gain-schedules). See [PID Tuning](../tutorials/4_pid_tuning.md) for the setup workflow.

The table sorts rows, interpolates between neighbors, and clamps to the nearest end row outside the range. Duplicate, negative or nonfinite keys, or nonfinite gains, invalidate the table. Use `valid()` and `empty()` to check it. Empty or invalid schedules use the fixed gains; `gainsAt(magnitude, fallback)` lets you inspect a lookup without moving anything.

```{doxygenstruct} lemlib::GainPoint
:members:
```

```{doxygenstruct} lemlib::PIDGains
:members:
```

```{doxygenclass} lemlib::GainSchedule
:members:
```

### PID members

```{doxygenclass} lemlib::PID
:members:
```

## Misc

```{doxygenfunction} lemlib::slew
```

```{doxygenfunction} lemlib::radToDeg
```

```{doxygenfunction} lemlib::degToRad
```

```{doxygenfunction} lemlib::sanitizeAngle
```

```{doxygenfunction} lemlib::angleError
```

```{doxygenfunction} lemlib::avg
```

```{doxygenfunction} lemlib::ema
```

```{doxygenfunction} lemlib::getCurvature
```
