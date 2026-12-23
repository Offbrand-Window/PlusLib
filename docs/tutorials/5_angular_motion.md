# 5 - Angular Motions

```{tip}
These examples assume a configured `chassis`. See [Configure your PlusLib chassis](2_configuration.md) for the motor, sensor and controller setup.
```

PlusLib offers two ways to turn using the angular PID controller: rotate in place, or lock one side of the drivetrain and swing around it. Either turn can target a field heading or a point.

## Turn To Heading

```{seealso}
{cpp:func}`turnToHeading <lemlib::Chassis::turnToHeading>` and {cpp:class}`TurnToHeadingParams <lemlib::TurnToHeadingParams>` API references.
```

This motion turns the robot to face a certain angle. This angle is absolute, meaning turning the robot to face 90 degrees will always cause the robot to face the same direction. 

The function has two required arguments, the angle to turn to (in degrees), and the timeout. This is a hard time limit for how long the movement can take (in milliseconds). After this time period has elapsed, the movement *will* end, no matter how complete it is.

Here's an example of the simplest call you can make:

```cpp
chassis.turnToHeading(270, 4000); // turns the robot to face 270 degrees,
                                  // with a timeout of 4000 ms
```

`pluslib::Chassis::turnToHeading()` also accepts two optional arguments.

Use `params` to customize the motion. Set `async` to `false` to wait for the turn to finish before running the next line.

Here's an example of the same function call from above, but with a speed limit of 120 and asynchronous execution:

```cpp
chassis.turnToHeading(
    270,
    4000,
    {.maxSpeed = 120}, // will never exceed 120
    true // this motion will not block execution
); 
```

## Turn To Point

```{seealso}
{cpp:func}`turnToPoint <lemlib::Chassis::turnToPoint>` and {cpp:class}`TurnToPointParams <lemlib::TurnToPointParams>` API references.
```

`turnToPoint` motions work exactly the same as `turnToHeading` motions, except they target a point in Cartesian coordinates on the field, instead of a heading. This is particularly useful if you want to turn to face a game object with a fixed position, from different starting positions.

```{tip}
For the best results, don't attempt to turn the chassis to points within 10" of the chassis. You'll get better results the farther away the point is from the bot.
```

Here's an example of how you'd use it:

```cpp
// turn to the point (53, 53) with a timeout of 1000 ms
chassis.turnToPoint(53, 53, 1000);
```

Similar to `turnToHeading`, the motion also takes two optional arguments, `params` and `async`. 

## Swing to Heading

```{seealso}
{cpp:func}`swingToHeading <lemlib::Chassis::swingToHeading>` and {cpp:class}`SwingToHeadingParams <lemlib::SwingToHeadingParams>` API references.
```

Swing motions are unique in that they only use half the drivetrain to move.

Here's an example of how you'd use a swing turn:

```cpp
chassis.setPose(0, 0, 0); // start at the origin, facing 0 degrees
chassis.swingToHeading(45, pluslib::DriveSide::LEFT, 4000); // lock the left wheels; turn to 45 degrees
```

The following illustration shows what this motion looks like if everything worked successfully:

```{image} ../assets/5_angular_motion/swing-turn.svg
:width: 400
:align: center
```

As with all the other turn motions `swingToHeading` also takes a `params` and `async` argument, which works exactly like the others do.

## Swing to Point

```{seealso}
{cpp:func}`swingToPoint <lemlib::Chassis::swingToPoint>` and {cpp:class}`SwingToPointParams <lemlib::SwingToPointParams>` API references.
```

`swingToPoint` works exactly like `swingToHeading`, except it turns to face a point rather than a heading.

```cpp
chassis.swingToPoint(53, 53, pluslib::DriveSide::LEFT, 4000); // face (53, 53) with the left wheels locked
```
As with all the other turn motions `swingToPoint` also takes a `params` and `async` argument, which works exactly like the others do.
