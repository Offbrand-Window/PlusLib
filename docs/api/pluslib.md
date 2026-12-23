# PlusLib API extensions

These are additions to the [main chassis API](chassis.md) from LemLib 0.5.6. Include `pluslib/api.hpp` and use namespace `pluslib`, or keep the original `lemlib` names. Both aliases refer to the same C++ classes.

## Native movement calls

```cpp
void moveToPath(std::vector<PathPoint> points, int timeout,
                MoveToPathParams params = {}, bool async = true,
                bool heading_lock = false);
void moveToPosePath(std::vector<Pose> poses, int timeout,
                    MoveToPosePathParams params = {}, bool async = true,
                    bool heading_lock = false);
void moveDistance(float distance, float theta, int timeout,
                  MoveDistanceParams params = {}, bool async = true,
                  bool heading_lock = true);
```

`PathPoint` is an XY field coordinate in inches. `Pose` also has theta, in compass degrees for these public path APIs. `MoveToPosePathParams` aliases `MoveToPathParams`; `MoveDistanceParams` aliases `MoveToPointParams`. `moveToPoint`, `moveToPose` and asset-based `follow` accept an optional trailing heading-lock flag. See [motion examples and behavior](../pluslib-motions.md).

## Gain scheduling

Use `GainPoint{setpoint, kP, kI, kD}` and choose `GainScheduleMode::ErrorMagnitude` (default) or `GainScheduleMode::MotionSetpoint`.

Construct a `GainSchedule` with a vector/initializer-list of rows. Inspect with `valid()`, `empty()`, and `gainsAt(magnitude, fallback)`. The lookup returns `PIDGains{kP, kI, kD}`, interpolating the adjacent knots and clamping outside the table.

`ControllerSettings` accepts an optional final `GainSchedule` (default empty). `PID` accepts an optional sixth `GainSchedule`; it also has `setGainSchedule`, `getGainSchedule`, `reset(float motionSetpoint)` and `setMotionSetpoint(float)`. Legacy calls with omitted schedules retain their original behavior. An invalid or empty table falls back to the original PID gains.

For detailed examples, interpolation rules, state changes, phase-specific anchors and tuning guidance, see [Gain scheduling](../gain-scheduling.md).
