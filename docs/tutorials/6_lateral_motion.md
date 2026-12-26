# 6 - Lateral Motion

```{tip}
These examples assume a configured `chassis`. See [Configure your PlusLib chassis](2_configuration.md) for the motor, sensor and controller setup.
```

Use [moveToPoint](#move-to-point) when you know **where to finish**, [moveToPose](#move-to-pose) when you also care **which way to face**, and [moveDistance](#move-distance) when you know **how far to drive** from the current position.

All three use inches for distance and milliseconds for the timeout. Headings are absolute field angles in degrees: 0° is +Y, 90° is +X. Tune both the angular and lateral PID controllers before testing. By default, `async = true` lets the call return before the motion finishes; pass `false` to wait. Waiting does not guarantee arrival: the motion can also time out or be cancelled.

## Move To Point

`moveToPoint` takes an absolute target `(x, y)` in field inches. By default it steers toward the point as it drives. You don't specify a final body heading; if you need one, use `moveToPose`.

Here's an example of how to use it:

```cpp
chassis.moveToPoint(10, 10, 4000); // move the chassis to (10, 10)
                                   // with a timeout of 4000 ms
```

Here's a visualization of how that movement would look:

```{image} ../assets/6_lateral_motion/move-to-point.svg
:align: center
:width: 600
```

The optional settings shared by these moves are `forwards` (default `true`), `maxSpeed` (127), `minSpeed` (0) and `earlyExitRange` (0 inches). Speeds are motor-command magnitudes on the 0–127 scale, not inches per second. Use a positive speed cap. A nonzero minimum speed allows an early exit for [motion chaining](8_motion_chaining.md); leave it at zero to favor settling.

For example, set `forwards = false` to approach with the back of the chassis:

```cpp
// move the chassis to x = 20, y = 15 with a timeout of 4000ms
// but face the point with the back of the chassis
chassis.moveToPoint(20, 15, 4000, {.forwards = false}, true);
```

### Hold a straight line with heading lock

Set `.headingLock = true` to **turn first, then drive straight** instead of continually curving toward the target. The chassis measures the direction from its starting position to the target when the move begins. With reverse travel, the body faces the opposite way and the chassis backs down the same line.

```cpp
// From (0, 0), align to +Y, then drive 24 inches to (0, 24).
chassis.moveToPoint(0, 24, 3000, {.maxSpeed = 70, .headingLock = true}, false);
```

The final `heading_lock` argument is another way to enable it: `chassis.moveToPoint(0, 24, 3000, {.maxSpeed = 70}, false, true);`. Here `false` means **wait** and `true` means **lock**. Point and pose moves are unlocked by default; either lock setting can enable the lock. The heading controller still corrects yaw, but a tank drive can't slide sideways back onto the line after a shove.

```{seealso}
{cpp:func}`moveToPoint <lemlib::Chassis::moveToPoint>` and {cpp:class}`MoveToPointParams <lemlib::MoveToPointParams>` API references.
```

## Move To Pose

Use `moveToPose` when you need to approach a target from a particular direction. In its default mode, PlusLib uses a [boomerang controller](https://www.desmos.com/calculator/sptjw5szex) to curve toward the requested pose.

This motion works very similarly to the previous motion, except it attempts to move to an intermediate carrot point that changes position as the chassis gets closer. We highly recommend that you play around with the Desmos graph for a bit to see how it works.

```{important}
A requested heading adds a constraint, not a guarantee of better position accuracy. Use `moveToPoint` if the final orientation doesn't matter.
```

Here's an example of how to use this motion:

```cpp
chassis.moveToPose(10, 10, 90, 4000); // move the chassis to (10, 10, 90)
                                      // with a timeout of 4000 ms
```

Here's a diagram of what that motion looks like:

```{image} ../assets/6_lateral_motion/move-to-pose.svg
:align: center
:width: 600
```

Like `moveToPoint`, `moveToPose` takes optional `params` and `async` arguments. Two additional settings apply to its normal curved approach: `lead` (default `0.6`) and `horizontalDrift` (default `0`, meaning use the drivetrain's configured value).

`lead` scales how far away the carrot point is away from the target point. Increasing it will cause the chassis to make a wider turn, while decreasing it will cause the turn to be tighter.

The `horizontalDrift` value controls how fast the chassis can move while turning. It lets you account for differences in traction between an all-omni drivetrain and one with center traction wheels. If you have a drift drive, we recommend starting with a value of 2, while a drivetrain with center traction wheels should start with a value of 8.

Here's an example of how they'd be used:

```cpp
chassis.moveToPose(
    0, // x = 0
    0, // y = 0
    0, // theta = 0
    4000, // timeout of 4000ms
    {.horizontalDrift = 8, .lead = 0.3f}
);
```

### Choose the final heading automatically

Pass `pluslib::pose::natural` **instead of a numeric theta**. A standalone move uses the direction from the chassis's measured start to the target. From `(0, 0)` to `(12, 12)`, that is 45° when driving forward. With `.forwards = false`, the body points the opposite way (225°, equivalent to −135°) while backing toward the same target.

```cpp
// From (0, 0), approach (12, 12) facing 45°. Wait for this move.
chassis.moveToPose(12, 12, pluslib::pose::natural, 3000, {.maxSpeed = 70}, false);
```

The heading is chosen **when the motion starts**, not when you queue it. If already at the target, the chassis keeps its current heading. Natural selects a target **orientation**; it does not turn on heading lock or plan around obstacles. A single move cannot see a future call. Use [a pose path](7_pure_pursuit.md) when you want the heading at a waypoint to consider the next leg too.

### Drive straight, then turn to the final pose

On `moveToPose`, heading lock separates the approach from the ending orientation. The chassis aligns to the line, drives it, then pivots at the destination to the requested body heading. All phases share one timeout. Use `.headingLock = true` or the trailing flag; `lead` and `horizontalDrift` do not shape this straight approach.

```cpp
// From (0, 0), drive north to (0, 24), then turn east (90°).
chassis.moveToPose(0, 24, 90, 3500, {.maxSpeed = 70}, false, true);
```

```{seealso}
{cpp:func}`moveToPose <lemlib::Chassis::moveToPose>` and {cpp:class}`MoveToPoseParams <lemlib::MoveToPoseParams>` API references.
```

## Move Distance

Use `chassis.moveDistance(distance, theta, timeout, params, async, heading_lock)` when you know how far to travel, not the final coordinate. **Distance is relative to the starting position; theta is an absolute field heading**, not a rotation relative to the robot. PlusLib measures the starting position when this motion actually starts.

```cpp
// Starting from (10, 20): face +X and drive 12 inches to (22, 20).
chassis.moveDistance(12, 90, 2500, {.maxSpeed = 65}, false);

// From there: keep facing +X and back up 12 inches toward (10, 20).
chassis.moveDistance(-12, 90, 2500, {.maxSpeed = 65}, false);
```

A positive distance drives forward by default. A negative distance **or** `.forwards = false` requests reverse travel; combining them still means reverse. `MoveDistanceParams` uses the same speed and exit settings as `MoveToPointParams`. Leave the options out for defaults, or pass `{}` if you want to set a later argument.

Unlike point and pose moves, **moveDistance is heading-locked by default**. It aligns to `theta` before translating. To let it steer toward the calculated endpoint instead, pass `false` as the last argument and leave `.headingLock` false:

```cpp
chassis.moveDistance(18, 0, 3000, {}, false, false); // 18 inches toward +Y, unlocked
```

This last call changes the approach, not the target. It does not require the robot to finish facing 0°. Use a pose move if the final body orientation must be controlled.
