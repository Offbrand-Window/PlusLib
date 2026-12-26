# 7 - Pure Pursuit

```{tip}
These examples assume a configured `chassis`. See [Configure your PlusLib chassis](2_configuration.md) for the motor, sensor and controller setup.
```

## Introduction

Choose a path by what you know:
- Have a few field coordinates? Use `moveToPath`. No path file is needed.
- Also know which way the robot should face at a waypoint? Use `moveToPosePath`.
- Already drew a path with its own speed profile? Export it and use `follow` as shown under [Files](#files).

## Compare the three motions

Watch what happens at **waypoint 1**, where the route turns from north to east, and then watch the robot's nose at **waypoint 3**. All three runs start at `(0, 0, 0°)` with the same three targets in order: `(0, 24)`, `(24, 24)`, `(36, 48)`. Distances are inches; 0° points up (+Y) and 90° points right (+X).

```{figure} ../assets/7_pure_pursuit/motion-comparison.gif
:alt: Three simulated robots follow the same numbered targets. The pose path bends to match heading arrows and finishes facing right. The coordinate path rounds corners without requesting a heading. The point chain changes targets at the diamond markers.

The trails show the robot's simulated center, not a line it is required to follow. All three use the same no-slip drivetrain model and a motor command cap of 82. This is a comparison of steering behavior, not a prediction of speed or accuracy on your field.
```

{download}`Open full-size animation (GIF) <../assets/7_pure_pursuit/motion-comparison.gif>` · {download}`View the finished trails without animation (PNG) <../assets/7_pure_pursuit/motion-comparison.png>`

These are **three alternatives**, not three parts of one autonomous. Start each run from the same pose.

**1. `moveToPosePath`: choose how the robot approaches.** The 45° and 55° headings shape the reference curve; the robot does not stop to turn at each arrow. At the last pose it turns to finish facing 90°, even though it approached from a different direction.

```cpp
chassis.moveToPosePath({{0, 24, 45}, {24, 24, 55}, {36, 48, 90}}, 10000,
                       {.maxSpeed = 82, .lookahead = 7.5}, false);
```

**2. `moveToPath`: choose where the route goes.** The robot aims 7.5 inches ahead along the connected straight segments. Near waypoint 1, that target can already be on the next leg, so the robot starts rounding the corner before reaching the dot. There is no requested final heading.

```cpp
chassis.moveToPath({{0, 24}, {24, 24}, {36, 48}}, 10000,
                   {.maxSpeed = 82, .lookahead = 7.5}, false);
```

**3. Chained `moveToPoint`: choose when to switch targets.** The robot aims only at the current point. The first two calls hand off when the robot crosses a line 2 inches before the target, without waiting to settle. The diamonds mark those actual handoffs. The last call leaves `minSpeed` at zero to settle near the final point, without requesting a heading.

```cpp
chassis.moveToPoint(0, 24, 10000, {.maxSpeed = 82, .minSpeed = 25, .earlyExitRange = 2}, false);
chassis.moveToPoint(24, 24, 10000, {.maxSpeed = 82, .minSpeed = 25, .earlyExitRange = 2}, false);
chassis.moveToPoint(36, 48, 10000, {.maxSpeed = 82}, false);
```

The final `false` makes each call wait until it finishes. A path gets one 10-second timeout for the whole route; each point call gets its own 10-second timeout. See [Motion Chaining](8_motion_chaining.md) for how to choose handoff settings.

## What is Pure Pursuit?

Pure pursuit steers toward a target **ahead** of the robot on a route. The animation below shows the circle-intersection method used for exported paths. For a native coordinate or pose path, PlusLib instead measures the lookahead distance along the route from its current progress. Both methods let the robot round a corner rather than stopping and turning at every point.

```{image} ../assets/7_pure_pursuit/pursuit.gif
:height: 400
:align: center
```

A larger lookahead smooths turns but can cut farther inside them. A smaller lookahead tracks a bend more closely but can cause oscillation. Leave clearance near obstacles and try a lower speed before tightening the lookahead.

## Coordinate paths

Give `chassis.moveToPath` the destinations in travel order, in field inches. The first leg starts at the robot's measured position **when this motion starts**; do not add a starting point just to initialize it. Use `setPose` only when you know the robot's actual pose.

```cpp
chassis.setPose(0, 0, 0);
chassis.moveToPath({{0, 12}, {8, 24}, {24, 36}}, 4000,
                   {.maxSpeed = 80}, false);
```

From the origin, the robot travels toward `(0, 12)`, then `(8, 24)`, and ends near `(24, 36)`. It need not touch each intermediate coordinate exactly. `4000` is one timeout in milliseconds for **all three legs**. The final `false` means wait for this motion to finish. The default is asynchronous (`true`).

## Per-waypoint parameters

Put common parameters **after the timeout**. Put exceptions **inside the coordinate they apply to**. Each exception changes only the leg **arriving at** that coordinate. It does not carry into the next one.

```cpp
chassis.moveToPath({
    {0, 12},                                    // use the path settings
    {8, 24, {.maxSpeed = 45, .lookahead = 4}},   // slow down for this bend
    {24, 36}                                    // back to the path settings
}, 5000, {.maxSpeed = 90, .lookahead = 7}, false);
```

| Parameter | Default | What it changes |
| --- | --- | --- |
| `forwards` | `true` | Set to `false` to back into the destination. The list order stays the same. |
| `maxSpeed` | `127` | Cap the wheel commands (1–127), not speed in inches per second. |
| `minSpeed` | `0` | Set a minimum requested drive command while moving; zero lets the robot slow down to settle. |
| `earlyExitRange` | `0` | Allow an early handoff within this distance in inches when the effective `minSpeed` is nonzero. |
| `lookahead` | `7.5` | How far ahead to aim during curved pursuit, in inches. Must be positive. |
| `headingLock` | `false` | If true, align to the line and drive a straight leg instead of steering along a curve. |

Only the fields you supply replace their path settings. For example, `.minSpeed = 0` removes an inherited minimum and `.headingLock = false` unlocks one leg even on a locked path. When setting multiple fields, write them in the order shown in the table (C++ designated initializer order). A path-level `earlyExitRange` applies at the **end** of the route. For an intermediate handoff, set it on the waypoint itself; see [Early exit at one waypoint](8_motion_chaining.md#early-exit-at-one-waypoint).

Speed and lookahead can change between legs without stopping. Switching drive direction or entering a locked leg may require a stop and turn. A repeated coordinate in `moveToPath` has no new leg, so its settings do nothing. To request an in-place turn at a coordinate, use a pose path instead.

## Pose paths

Use `chassis.moveToPosePath` when heading matters too. Each waypoint is `{x, y, theta}`, or `{x, y, theta, {parameters}}`. Heading is the direction the **body** should face, in degrees clockwise from +Y: 0° is +Y, 90° is +X. On an unlocked leg, PlusLib builds a smooth curve with that direction at the waypoint. The intermediate heading shapes the curve; it is not a promise that the real robot will settle at that angle there. At the final pose the chassis turns to settle to the requested heading.

```cpp
chassis.moveToPosePath({
    {0, 18, 0},
    {12, 30, 70, {.maxSpeed = 50}},
    {30, 35, 90}
}, 6500, {.maxSpeed = 80}, false);
```

Per-waypoint options work just as they do with coordinate paths. To store a route with overrides, use `std::vector<pluslib::PathPoint>` for coordinates or `std::vector<pluslib::PosePathPoint>` for poses. Older `std::vector<pluslib::Pose>` lists with numeric headings still work. To stop and pivot without translating, repeat the position with another heading, e.g. `{0, 18, 0}, {0, 18, 90}`.

## Natural headings

Write `pluslib::pose::natural` instead of guessing a number when the next waypoint should determine how you leave a bend:

```cpp
chassis.setPose(0, 0, 0);
chassis.moveToPosePath({
    {0, 24, pluslib::pose::natural, {.maxSpeed = 50}},
    {24, 24, 90}
}, 5000, {.maxSpeed = 85}, false);
```

The robot approaches the first point going north (0°) and leaves going east (90°). The turn is shared between the two legs: the reference curve faces **45°** at the first point. The 50 speed cap applies *on the way in*; the next leg uses 85 and finishes facing the explicit 90°. Natural heading is a local choice, not a search for the shortest or fastest path.

- **Reverse:** Each leg uses its body direction before blending the headings. If both legs in the north-to-east example were reversed, the body would face southwest (225°) at the bend.
- **Ends and repeats:** The final pose uses the incoming direction. At the starting location it uses the outgoing direction if available. Repeated positions are skipped to find the nearest distinct neighbors; if neither exists, it keeps the current or previously resolved heading.
- **U-turns and locked corners:** If incoming and outgoing body directions are nearly opposite, PlusLib can finish the approach and pivot in place instead of making a loop. If both adjacent legs are heading-locked, natural selects the outgoing body direction at the shared corner so the chassis need not turn twice.
- **A single pose:** `moveToPose(x, y, pluslib::pose::natural, ...)` only knows its own start and destination. If you want it to anticipate the *next* point, put both in one pose path.

The following file workflow is an alternative to both native path functions.

## Creating Paths

You can use [path.jerryio.com](https://path.jerryio.com) to generate paths for the autonomous.

Using the Path Generator is simple:
 - Select the **LemLib** export format. PlusLib reads this existing file format directly; you do not need to convert it.
 - Left click drag to move existing waypoints (big purple circles).
 - Left click to add a waypoint.
 - Right click to remove a waypoint.

Another feature of the path.jerryio is the ability to make the robot go faster or slower at certain points. The planner will automatically slow down the robot around sharp corners and decelerate as it approaches the end of the path. You can view the velocity of the path at each waypoint on the speed graph at the bottom of the page. See the video below:

```{image} ../assets/7_pure_pursuit/custom_speed.gif
:height: 400
:align: center
```

For further information on the path.jerryio, check out its [user guide](https://github.com/Jerrylum/path.jerryio/wiki).

## Files

Path.jerryio saves paths as .txt files. You can upload this file to your robot, and reupload it again to path.jerryio for further modification later on.

To upload the path, all you need to do is save the .txt file to the `static` folder in your project. To do this, click `Ctrl + S` on Windows, or `⌘ + S` on Mac, then browse to the `static` folder and select it. Now if you hit save, it will automatically save to the file in your `static` folder.

Almost there! Now we just need to tell the robot to follow the path. Use `pluslib::Chassis::follow` to run the exported path. Below is an example of how to use it:
```cpp
// path file name is "example.txt".
// "." is replaced with "_" to overcome c++ limitations
ASSET(example_txt);
ASSET(example2_txt);

void autonomous() {
    // set chassis pose
    chassis.setPose(0, 0, 0);
    // lookahead distance: 15 inches
    // timeout: 2000 ms
    chassis.follow(example_txt, 15, 2000, true, false);
    // follow the next path, but with the robot going backwards
    chassis.follow(example2_txt, 15, 2000, false, false);
}
```

Each call uses a 15-inch lookahead and a 2,000 ms timeout. The fourth argument (`forwards`) makes the first path run forward and the second in reverse. The fifth argument (`async`) is `false` in both calls, so neither returns until its motion ends.

### Heading lock on an exported path

A sixth argument after `async` enables heading lock. For example, in the code above, replace the first call with:

```cpp
chassis.follow(example_txt, 15, 2000, true, false, true);
```

The final `true` makes the chassis align and drive separate straight legs through the file's samples, using the authored speed values as limits rather than steering toward a lookahead target. The timeout still covers the entire file. Dense exports may cause many stops; if you want just a few straight legs, use a sparse `moveToPath` list with `.headingLock = true`. For ordinary curved file following, omit the sixth argument.

```{attention}
The position of the robot when it starts following the path is critical. It does not need to be very close, but it is easy to accidentally make the robot start at the end of the path than at the start of the path. You can identify the end of the path with the checkered flag at the end of the path. If you do make this mistake, it will seem that the robot is barely moving, not moving where its supposed to, or even not moving at all. 
```
