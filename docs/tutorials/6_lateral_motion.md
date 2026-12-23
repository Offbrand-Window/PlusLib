# 6 - Lateral Motion

```{tip}
These examples assume a configured `chassis`. See [Configure your PlusLib chassis](2_configuration.md) for the motor, sensor and controller setup.
```

Use `chassis.moveToPoint` to reach a field coordinate, or `chassis.moveToPose` when the final heading matters too. Both PlusLib motions use the angular and lateral PID controllers, so tune both before testing.

## Move To Point

`moveToPoint` is the simplest and fastest method of getting to a point on the field. It moves the chassis to an absolute position in Cartesian coordinates (in inches). The motion will attempt to keep the chassis facing the target point at all times during the motion, and will end the motion facing it as well.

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

The optional `params` argument controls the motion, and `async` determines whether the call waits for it to finish. To align first and then hold a straight heading instead of continuously steering toward the point, see [heading lock](../pluslib-motions.md#heading-lock).

Here's an example of that:

```cpp
// move the chassis to x = 20, y = 15 with a timeout of 4000ms
// but face the point with the back of the chassis
chassis.moveToPoint(20, 15, 4000, {.forwards = false}, true);
```

```{seealso}
{cpp:func}`moveToPoint <lemlib::Chassis::moveToPoint>` and {cpp:class}`MoveToPointParams <lemlib::MoveToPointParams>` API references.
```

## Move To Pose

Use `moveToPose` when you need to approach a target from a particular direction. In its default mode, PlusLib uses a [boomerang controller](https://www.desmos.com/calculator/sptjw5szex) to curve toward the requested pose.

This motion works very similarly to the previous motion, except it attempts to move to an intermediate carrot point that changes position as the chassis gets closer. We highly recommend that you play around with the Desmos graph for a bit to see how it works.

```{important}
This motion tends to be a bit slower than the `moveToPoint`, so you should prefer `moveToPoint` where you do not need the extra accuracy.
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

Like the other motions, `moveToPose` takes optional `params` and `async` arguments. However, `MoveToPoseParams` has a little more going on, so its worth discussing in a little more detail.

In particular, the `lead` and `horizontalDrift` members are specific to the boomerang algorithm.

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

```{seealso}
{cpp:func}`moveToPose <lemlib::Chassis::moveToPose>` and {cpp:class}`MoveToPoseParams <lemlib::MoveToPoseParams>` API references.
```
