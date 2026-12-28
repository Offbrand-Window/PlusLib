# PlusLib odometry

## General

```{doxygenfunction} lemlib::update
```

```{doxygenfunction} lemlib::init
```


## Optional wall localization

The 0.3.0 source build leaves standard odometry active by default. Use `pluslib::enableWallLocalization(config)` to opt in, `pluslib::disableWallLocalization()` to return to standard odometry from the current pose, and `pluslib::getWallStats()` to see accepted and rejected readings. See [distance-sensor setup and tuning](../distance-sensors.md) for configuration, modes and examples.

## Pose

A `pluslib::Pose` stores `x`, `y` and `theta`. A chassis pose returned by `getPose()` uses field inches and degrees clockwise from +Y; `getPose(true)` returns its angle in radians. A pose is not a place to store per-waypoint options: for that use [PosePathPoint](chassis.md#pose-paths-and-natural-headings).

### Natural heading

`pluslib::pose::natural` (also `pluslib::Pose::natural`) is a **target selector**, not a measured angle. Use it only in the heading slot for `moveToPose` or `moveToPosePath`, not in `setPose`, a turn command or heading arithmetic.

- **One target:** PlusLib uses the bearing from the measured start to the target. From `(0, 0)` to `(12, 0)`, that is 90° forwards or −90° backwards. If the robot is already there, it keeps its body heading.
- **Inside a pose path:** PlusLib blends the incoming and outgoing **body** directions. Backward legs use body bearings opposite the direction of travel. A 0° incoming and 90° outgoing body direction normally yield 45°. This is a local tangent, not a global shortest-time plan.
- **Corners and repeated coordinates:** Coincident positions supply no travel direction. An explicit heading at a repeated position can request a pivot. Near-opposite body directions at a natural corner use a pivot rather than an arbitrary halfway tangent. When both adjacent legs are heading-locked, the robot can pivot directly to the outgoing straight-leg bearing.

Use a number instead when you need a specific final orientation. The robot's ability to track the target still depends on odometry, tuning and available traction. See [Lateral Motion](../tutorials/6_lateral_motion.md) for a standalone move or [Pure Pursuit](../tutorials/7_pure_pursuit.md) for waypoint lists.

### Pose members

```{doxygenclass} lemlib::Pose
:members:
```

The `pluslib::format_as(const Pose&)` helper formats a pose as a string for logging. See its declaration in [pose.hpp](https://github.com/Offbrand-Window/PlusLib/blob/main/include/lemlib/pose.hpp).
