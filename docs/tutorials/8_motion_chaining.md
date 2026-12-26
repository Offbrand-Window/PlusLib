# 8 - Motion Chaining

```{tip}
These examples assume a configured `chassis`. See [Configure your PlusLib chassis](2_configuration.md) for the motor, sensor and controller setup.
```

## Introduction

We use motion chaining when we have a path that cannot be described with one single motion. For example, imagine we want to go around an obstacle like so:

```{image} ../assets/8_motion_chaining/path-around-obstacle.svg
:align: center
:width: 600
```

A [coordinate-list path](7_pure_pursuit.md#coordinate-paths) is one way to go around the obstacle. Chaining is another: it lets you combine different PlusLib motions and choose when to hand off from one to the next.

[Watch the same three waypoints as a pose path, a coordinate path and chained point moves](7_pure_pursuit.md#compare-the-three-motions). The diamonds show where the point calls actually hand off.

Perhaps you thought to use two `Chassis::moveToPose` motions like this:

```{image} ../assets/8_motion_chaining/boomerang-chaining-around-obstacle.svg
:align: center
:width: 600
```

With default settings, the first motion slows down to settle at the midpoint. If you only need to pass near that point, an early exit can shorten the pause. If you want one continuous curve instead, put both targets in a pose path.

## What is motion chaining?

Chaining means handing control to the next motion without waiting for the first one to settle completely. PlusLib stops its motor commands at a motion boundary; a shorter pause does not guarantee continuous wheel speed.

### Minimum Speed

Set a nonzero `minSpeed` when you want the chassis to keep driving as it approaches a handoff. This is a minimum requested command, not a guaranteed physical speed. It does not raise the `maxSpeed` cap or eliminate steering, acceleration limits, or a required pivot. Leave it at zero for a target where you want a settled stop.

```{tip}
During a 2d motion a ratio will be applied to ensure that the left power to right power ratio is maintained even if they are above `maxSpeed`.
```

### Exiting

Decide whether to hand off based on a positional tolerance (early exit) or on an external event (cancellation).

#### Early Exit Range

A positive `earlyExitRange` with a nonzero effective `minSpeed` lets the motion finish short of the exact target. Use degrees for a turn or swing and inches for a point, pose or path.

### Early exit at one waypoint

Ordinary coordinate and pose paths can pass through intermediate waypoints without settling. Use a **local early exit** when you specifically want to finish an approach short and continue from the measured location. A range on the whole path applies only to its endpoint; a range **inside a waypoint** applies to that waypoint's incoming leg.

```cpp
chassis.moveToPath({
    {0, 12},                                      // ordinary waypoint
    {12, 24, {.minSpeed = 20, .earlyExitRange = 2}},
    {24, 24}                                      // final target: settle normally
}, 5000, {.maxSpeed = 80}, false);
```

The second leg can hand off within 2 inches of `(12, 24)`. The third leg does not inherit that minimum or range. Do the same for a pose path by putting the options after its heading. A handoff may stop and realign; a direction change or a repeated pose with a different heading may need a pivot. For a smooth bend that anticipates the next point instead, keep the waypoints in the same pose path and use a [natural heading](7_pure_pursuit.md#natural-headings) without an early exit.

### Timing and waiting

A path is **one motion**, not one queued command per point. Its timeout starts when it begins running, and includes the turns, drives and handoffs. With `async = false`, the caller waits for that motion to end; with the default `true`, it returns after the motion starts (so it can still wait behind an earlier one). Two separate movement calls each have their own timeout. Neither a timeout nor a returned call proves the robot arrived; check the measured pose when the next step depends on position.

For an asynchronous path, `chassis.waitUntil(distance)` waits for that much measured travel, or until the motion ends. It does **not** mean “wait for waypoint number N.” Use `chassis.waitUntilDone()` to wait for the motions already accepted by the chassis to finish.

### Motion Cancellation

Use `chassis.cancelMotion()` to end the **current motion**. On a path this cancels the remaining waypoints too, not just the active leg. Other queued motions can still start. Use `chassis.cancelAllMotions()` to stop the active one and clear pending ones as well. A competition-mode change can also interrupt a running path. For example, you might cancel a move when a sensor detects a ball:

```cpp
void intakeBall() {
    chassis.setPose(0, 0, 0);
    pluslib::Pose intakeBallTarget(0, 24);

    // spin intake
    intake();
    // move towards ball
    chassis.moveToPoint(intakeBallTarget.x, intakeBallTarget.y, 1500, {.minSpeed=48});

    // Wait until a ball has been intaked.
    // Or until the motion has stopped after which, the state of
    // the intake is very unlikely to change and we'd be wasting time
    while (chassis.isInMotion() && !isBallInIntake()) {
        pros::delay(10); // don't consume all the cpu's resources
    }

    // Cancel and move on to the next motion since the purpose of the first is complete.
    // If the motion had exited before a ball was detected, then this will do nothing.
    chassis.cancelMotion();
}
```

## Example

### Introduction Example

Let's revisit the example from the introduction, to see how you might actually implement it.

```{image} ../assets/8_motion_chaining/boomerang-chaining-around-obstacle-with-coords.svg
:align: center
:width: 600
```

Here's how you'd implement this movement in code:

```cpp
void goAroundObstacle() {
    chassis.setPose(0, 0, 90);

    // go around obstacle to prevent hitting it
    chassis.moveToPose(
        48,
        -24,
        90,
        2000,
        {.minSpeed=72, .earlyExitRange=8}
        // a minSpeed of 72 means that the chassis will slow down as
        // it approaches the target point, but can hand off without settling

        // an earlyExitRange of 8 allows a handoff near
        // the target point (not necessarily exactly 8 inches away)
    );

    // go to target position
    chassis.moveToPose(64, 3, 0, 2000);
}
```

### Turning Example

Sometimes you might want to make a turn at the beginning of a movement to create a better path for a `moveToPose`. 
This is especially important if the next motion has a high minSpeed, because it will cause the motion to not wait until it is facing the target, and rather immediately start going forward.

Here's a drawing of a possible use case:

```{image} ../assets/8_motion_chaining/chain-with-turn.svg

```

And here's how you would implement that movement:

```cpp
// turn the chassis to 90 degrees, so it faces away from the goal
chassis.swingToHeading(
    90,
    pluslib::DriveSide::LEFT, // pivot around the left side
    500,
    {.minSpeed = 127, .earlyExitRange = 20}
    // minSpeed 127 means the chassis will move as fast
    // as possible to make this turn
    // the earlyExitRange of 20 means that the chassis
    // will exit once it gets within 20 degrees of the
    // target angle
);

// The turn can hand off early; the actual speed and heading depend on tuning and available traction.

// now we can move the chassis to the desired point
chassis.moveToPose(120, 10, 0, 1000);
```
