# PlusLib chassis API

## Chassis

Use `pluslib::Chassis` to command a configured drivetrain. Positions and distances below are in inches; headings are in degrees clockwise from field +Y. Each motion takes one timeout in milliseconds. By default the call is asynchronous; pass `false` for `async` if the next statement must wait for the motion to finish.

### Coordinate paths and per-waypoint options

Use `moveToPath` for a list of coordinates, or `moveToPosePath` when a waypoint's heading should shape the route. Both take the path, timeout, path-wide options, `async` and an optional trailing heading-lock flag. Neither needs a path file. For a motion profile stored in a file, use `follow` instead.

```cpp
chassis.moveToPath({
    {0, 12},                         // use the path defaults
    {12, 24, {.maxSpeed = 45}},       // slow only the approach to (12, 24)
    {24, 36}                         // use 90 again
}, 5000, {.maxSpeed = 90, .lookahead = 6}, false);
```

The third member of `PathPoint{x, y, params}` is a `PathParamsOverride`. Each setting applies to the leg **arriving at this waypoint**. Unspecified fields come from the whole path, not the previous waypoint: all three legs above use a 6-inch lookahead. An explicit `false` or `0` overrides the path value when valid for that field. You cannot override the shared timeout or `async` at a waypoint.

| Field (declaration order) | Path default | Effect |
| --- | --- | --- |
| `forwards` | `true` | Use `false` to back into the waypoint. |
| `maxSpeed` | `127` | Upper motor command while approaching. Use a positive value up to 127. |
| `minSpeed` | `0` | Minimum moving command. Zero allows the controller to slow down fully. |
| `earlyExitRange` | `0` | End tolerance in inches when the effective minimum speed is nonzero. At path level this applies at the end; set a positive range explicitly on an interior waypoint to request an early handoff there. |
| `lookahead` | `7.5` | Positive pursuit distance in inches; smaller values follow bends more tightly. |
| `headingLock` | `false` | Align to the leg and drive straight instead of following a curve. |

Speed and lookahead can change without stopping at each knot. A direction change, locked corner, explicit pivot or early handoff may separate two runs. A path-level heading-lock flag sets the default; `.headingLock = false` at one waypoint selects pursuit for its approach. See [Pure Pursuit](../tutorials/7_pure_pursuit.md) and [Motion Chaining](../tutorials/8_motion_chaining.md).

### Pose paths and natural headings

A `PosePathPoint` adds a body heading **before** the optional settings: `{x, y, theta, params}`. Keep a numeric heading when the approach direction matters. Use `pluslib::pose::natural` when the neighboring points should choose it.

```cpp
// Starting at (0, 0), facing north.
chassis.moveToPosePath({
    {0, 24, pluslib::pose::natural, {.maxSpeed = 55}},
    {24, 24, 90}
}, 5000, {.maxSpeed = 85}, false);
```

At the first waypoint the incoming leg points north (0°) and the next leg points east (90°), so the natural body heading is 45°. This shapes the path through the corner; it does not order a stop at 45°. A final natural waypoint has no outgoing leg, so it uses the approach direction. A standalone `moveToPose(x, y, pluslib::pose::natural, ...)` also uses just the approach from the robot's measured start, not the destination of a later call. See [Pose and natural headings](odom.md#natural-heading) for reverse travel and reversals. Existing `std::vector<pluslib::Pose>` lists work without changes; store overrides in a `std::vector<pluslib::PosePathPoint>`.

### Straight-line heading lock and signed distance

| Call | What heading lock does |
| --- | --- |
| `moveToPoint` | Align to the line from the measured start to the target, then drive it. |
| `moveToPose` | Drive the line, then pivot to the requested ending body heading. |
| `moveToPath` / `moveToPosePath` | Treat locked legs as straight segments rather than rounding their corners. |
| `follow` | Pass its trailing `heading_lock` flag to align and drive straight between asset samples; normal playback follows the stored profile. |
| `moveDistance` | Drive a signed distance from the measured start along a field heading. Heading lock defaults to **true** for this call only. |

```cpp
chassis.moveToPoint(12, 24, 3000, {.headingLock = true}, false);
chassis.moveDistance(-12, 90, 2500, {.maxSpeed = 60}, false);
```

The second call backs up 12 inches facing east. Distance is relative to the start **when the motion executes**; 90° is an absolute field heading. Negative distance **or** `.forwards = false` requests reverse, not a double reversal when both are used. To unlock a distance drive, pass a final `false` and leave `.headingLock` false. Heading lock corrects yaw: it does not make a tank drive strafe or correct a sideways slip without changing its heading. See [Lateral Motion](../tutorials/6_lateral_motion.md).

### Chassis member declarations

```{doxygenclass} lemlib::Chassis
:members:
```

## Movement Options

`MoveToPathParams` holds path defaults. `MoveToPosePathParams` is the same type; `MoveDistanceParams` is an alias for `MoveToPointParams`. Use `PathParamsOverride` only inside a waypoint. Its optional fields follow the same declaration order as the path defaults.

```{doxygenstruct} lemlib::MoveToPathParams
:members:
```

```{doxygenstruct} lemlib::PathParamsOverride
:members:
```

```{doxygenstruct} lemlib::PathPoint
:members:
```

```{doxygenstruct} lemlib::PosePathPoint
:members:
```

```{doxygenstruct} lemlib::TurnToPointParams
:members:
```

```{doxygenstruct} lemlib::TurnToHeadingParams
:members:
```

```{doxygenstruct} lemlib::SwingToPointParams
:members:
```

```{doxygenstruct} lemlib::SwingToHeadingParams
:members:
```

```{doxygenstruct} lemlib::MoveToPoseParams
:members:
```

```{doxygenstruct} lemlib::MoveToPointParams
:members:
```

## Builder Classes

```{doxygenclass} lemlib::TrackingWheel
:members:
```

```{doxygenclass} lemlib::OdomSensors
:members:
```

```{doxygennamespace} lemlib::Omniwheel
```

```{doxygenclass} lemlib::Drivetrain
:members:
```

### Controller settings and optional gain schedules

`ControllerSettings` takes the existing nine settings for each chassis PID. Pass a `GainSchedule` as the optional tenth argument to schedule that controller; omit it to keep fixed gains. Lateral tables use inches, angular tables use degrees. A schedule changes the gains, not your slew rate or exit conditions. See [Configuration](../tutorials/2_configuration.md), [PID Tuning](../tutorials/4_pid_tuning.md) and the [gain schedule API](utils.md#gain-schedules).

```{doxygenclass} lemlib::ControllerSettings
:members:
```

### Exit conditions and drive curves

```{doxygenclass} lemlib::ExitCondition
:members:
```

```{doxygenclass} lemlib::DriveCurve
:members:
```

```{doxygenclass} lemlib::ExpoDriveCurve
:members:
```
