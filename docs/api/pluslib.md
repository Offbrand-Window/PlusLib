# PlusLib API extensions

The full reference now describes these features under [Chassis](chassis.md), [Pose](odom.md#pose), and [PID](utils.md#pid). This page retains the short combined reference and existing bookmarks.

Use `pluslib::Chassis` to follow a list of waypoints or drive a signed distance. Include `"pluslib/api.hpp"` for the movement types and optional PID gain schedules below. For turns, swings and the rest of the chassis interface, see the [chassis reference](chassis.md).

## Chassis movement calls

```cpp
void moveToPath(std::vector<PathPoint> points, int timeout,
                MoveToPathParams params = {}, bool async = true,
                bool heading_lock = false);
void moveToPosePath(std::vector<PosePathPoint> poses, int timeout,
                    MoveToPosePathParams params = {}, bool async = true,
                    bool heading_lock = false);
void moveToPosePath(std::initializer_list<PosePathPoint> poses, int timeout,
                    MoveToPosePathParams params = {}, bool async = true,
                    bool heading_lock = false);
void moveToPosePath(std::vector<Pose> poses, int timeout,
                    MoveToPosePathParams params = {}, bool async = true,
                    bool heading_lock = false);
void moveDistance(float distance, float theta, int timeout,
                  MoveDistanceParams params = {}, bool async = true,
                  bool heading_lock = true);
```

**Waypoint types:** `PathPoint{x, y, params}` and `PosePathPoint{x, y, theta, params}` use field inches; theta is in degrees clockwise from +Y. Omit `params` to use the whole-path settings. Existing braced lists and `std::vector<Pose>` continue to work. Use `std::vector<PosePathPoint>` when storing pose waypoints with overrides.

`params` is a `pluslib::PathParamsOverride`. Its members, in declaration order, are `forwards` (bool), `maxSpeed`, `minSpeed`, `earlyExitRange`, `lookahead` (floats), and `headingLock` (bool). Each is a `std::optional`: an omitted field inherits its whole-path setting; an explicitly supplied field overrides that setting **only for the leg ending at this point**. The timeout and async arguments apply to the entire path and are not waypoint options.

**Natural heading:** Pass `pluslib::pose::natural` (also `pluslib::Pose::natural`) as the target theta of `moveToPose` or `moveToPosePath`. The former has only its approach direction; the latter can also use the next waypoint to shape an intermediate tangent. See the [worked 45° example](../pluslib-motions.md#choose-a-natural-heading).

`MoveToPosePathParams` aliases `MoveToPathParams`; `MoveDistanceParams` aliases `MoveToPointParams`. `moveToPoint`, `moveToPose` and asset-based `follow` accept an optional trailing heading-lock flag. See [motion examples and behavior](../pluslib-motions.md).

## Gain scheduling

Use `pluslib::GainPoint{setpoint, kP, kI, kD}` and choose `GainScheduleMode::ErrorMagnitude` (default) or `GainScheduleMode::MotionSetpoint`.

Construct a `GainSchedule` with a vector/initializer-list of rows. Inspect with `valid()`, `empty()`, and `gainsAt(magnitude, fallback)`. The lookup returns `PIDGains{kP, kI, kD}`, interpolating the adjacent knots and clamping outside the table.

`ControllerSettings` accepts an optional final `GainSchedule` (default empty). `PID` accepts an optional sixth `GainSchedule`; it also has `setGainSchedule`, `getGainSchedule`, `reset(float motionSetpoint)` and `setMotionSetpoint(float)`. Legacy calls with omitted schedules retain their original behavior. An invalid or empty table falls back to the original PID gains.

For detailed examples, interpolation rules, state changes, phase-specific anchors and tuning guidance, see [Gain scheduling](../gain-scheduling.md).
