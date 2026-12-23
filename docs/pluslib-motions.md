# PlusLib motions: paths, heading lock and distance

To follow field coordinates, use `moveToPath`; to specify headings at the waypoints, use `moveToPosePath`. To drive a signed distance along a bearing, use `moveDistance`. The examples below assume you have [installed PlusLib](download.md) and [configured a chassis](tutorials/2_configuration.md).

## Coordinates and timing

- Use **inches** in field coordinates. `chassis.setPose(x, y, theta)` uses compass headings: 0° points along +Y, 90° toward +X, with degrees increasing clockwise.
- Timeout is milliseconds for the **entire accepted motion once it starts**, not a fresh timeout per waypoint. The default async argument is `true`. A call with `false` waits for its own motion to finish. An async call may wait for admission behind an existing movement.
- Input coordinate lists are owned by the queued motion. Still keep the chassis, motor groups and tracking sensors alive until all accepted async work finishes.
- Speed values use the PROS -127 to 127 command scale, not inches per second. Use positive maximum/minimum magnitudes and `forwards` or signed distance to determine movement direction.

## Coordinate-list pure pursuit

```cpp
chassis.moveToPath({{0, 12}, {8, 24}, {24, 36}}, 4000,
                   {.forwards = true, .maxSpeed = 80, .lookahead = 7.5f}, false);
```

The robot begins from its measured pose and follows the ordered path. You can include your starting coordinate as the first waypoint, but you don't have to. Pure pursuit selects a location ahead of the robot and uses the curvature needed to reach it to determine the two wheel commands. The path has monotonic progress through ordered segments, rather than globally jumping to the nearest coordinate on a crossing route. It tracks a polyline and can round corners; **it is not a stop-and-turn sequence of point motions**.

A bigger lookahead smooths turns but may cut inside corners; a smaller one can follow more tightly at the cost of sharper turns or oscillation. Start slow and leave space around obstacles. The motion can stop to realign if the target gets too far behind its effective direction of travel.

The default parameters are:

| Option | Default | Purpose |
| --- | --- | --- |
| `forwards` | `true` | Set false to traverse in reverse. |
| `maxSpeed` | `127` | Limit motor command magnitude. Try a much lower value on a new route. |
| `minSpeed` | `0` | Nonzero minimum when moving. May make an intentional early exit possible. |
| `earlyExitRange` | `0` | Endpoint early-exit range, inches; only has effect with nonzero minSpeed. |
| `lookahead` | `7.5` | Lookahead distance, inches; must be positive. |
| `headingLock` | `false` | Switch to separate straight line segments, rather than curved pursuit. |

If you need an accurate endpoint, favor zero minimum speed and sufficient timeout. For faster chaining, experiment with the existing min-speed/early-exit conventions, aware that endpoints may finish short and PlusLib stops motor commands at motion boundaries. Invalid/non-finite coordinates and overlarge route lists are rejected rather than commanding a malformed route.

## Waypoints with a heading

```cpp
chassis.moveToPosePath({{0, 18, 0}, {12, 30, 70}, {30, 35, 90}},
                       6500, {.maxSpeed = 75, .lookahead = 5.0f}, false);
```

Each row is `{x, y, theta}`. The route is generated with cubic Hermite curves: the curve goes through the coordinate knots, and each waypoint theta shapes its travel tangent into and out of that knot. The heading is the desired **body orientation**, so backward travel reverses the path tangent relative to that orientation. The same heading at the next location can be carried through continuously. At the final point, a stationary rotation settles the requested body heading under the same overall timeout.

The path-following robot may round an intermediate knot or heading. The path reference contains the desired heading, but actual error depends on lookahead, controller tuning, available grip and turning radius. A tank drive cannot satisfy an arbitrary heading while translating sideways. Large heading changes on a very short route may make the trajectory impractical; design feasible curves with space and test them slowly.

For an intentional stop and pivot at a waypoint, repeat its location with a different heading:

```cpp
chassis.moveToPosePath({{0, 18, 0}, {0, 18, 90}, {24, 18, 90}},
                       6500, {.maxSpeed = 60}, false);
```

Distinct locations normally use a continuous curve without resetting the controller at each knot. Repeating a position with a distinct theta finishes the current run, turns in place and begins the next run. Each segment is sampled finely (approximately 1.5 inches maximum between samples); PlusLib bounds the generated route size to 4096 points. Oversize generated geometry is not executed.

## Heading lock

Heading lock is available as a trailing argument after `async`, or via `headingLock` on the point/pose/path parameter structures.

```cpp
// Both examples choose a straight travel line to the target.
chassis.moveToPoint(24, 30, 3500, {.maxSpeed = 65}, false, true);
chassis.moveToPose(24, 48, 90, 4000,
                   {.maxSpeed = 65, .headingLock = true}, false);

// A whole heading-locked coordinate route:
chassis.moveToPath({{24, 60}, {44, 60}}, 6000,
                   {.maxSpeed = 65}, false, true);

// Heading lock also honors each requested body orientation at poses.
chassis.moveToPosePath({{44, 36, 270}, {20, 36, 0}}, 7000,
                       {.maxSpeed = 60, .headingLock = true}, false);
```

The controller aligns in place to the bearing of the target, then tracks that fixed heading while driving the straight segment. Locked pose motions turn in place again to the requested ending orientation. Locked paths treat corners as separate straight legs, using in-place turns between different directions.

Heading lock does not mean zero angular motor correction: the two wheel commands correct heading error. It means the commanded bearing stays fixed, rather than steering toward a changing target angle. If the robot is displaced sideways or slips, it may not reach the endpoint within the tolerance; allow room and handle timeouts. The controller cannot physically correct cross-track error without some change of direction. It also cannot guarantee a perfectly straight line on real hardware. Tune slew and speeds to avoid unnecessary rapid pivots; locked moves and normal curved moves serve different needs.

The asset-based PlusLib motion `follow(path, lookahead, timeout, forwards, async, heading_lock)` can also use the trailing flag. It follows the existing profile in its default mode; when locked it makes straight legs through the asset's points. For locked routes use a sparse coordinate list rather than a dense asset, to avoid unnecessary stops.

## Drive a distance instead of calculating a point

```cpp
// From the measured starting pose, travel 24 inches north.
chassis.moveDistance(24, 0, 3000,
                     {.maxSpeed = 70}, false, true);

// Face east during the drive, travel 12 inches west in reverse.
chassis.moveDistance(-12, 90, 2400,
                     {.maxSpeed = 55}, false, true);
```

The heading is an **absolute field bearing**, not an angle relative to the robot. In locked mode it aligns to that bearing, then drives the requested translation. The starting pose is captured when the motion begins. Negative distance **or** `forwards=false` selects backward travel; two reverse indications do **not** cancel each other.

```text
signedTravel = direction * abs(distance)
targetX = startingX + signedTravel * sin(thetaDegrees * pi / 180)
targetY = startingY + signedTravel * cos(thetaDegrees * pi / 180)
```

For example, starting from (10, 20), a positive 12-inch move at 90° targets (22, 20), and the negative version targets (-2, 20). `moveDistance` defaults to heading lock. Pass a final `false` and leave `headingLock` false to use PlusLib’s default point steering to the computed endpoint. The unlocked steering behavior does not impose a final orientation.

## Gain scheduling

The native lateral and angular chassis PIDs also support optional [gain scheduling](gain-scheduling.md) in 0.2.0. You can configure a multi-knot table by distance and by turn magnitude rather than manually reassigning gains before every move. Both scheduling modes preserve the configured ceilings, exit conditions and timing behavior.

## Cancellation, limits and validation

Use the original `chassis.cancelMotion()` for the active motion, `cancelAllMotions()` for all accepted motions, `waitUntil(distance)` for travel progress, and `waitUntilDone()` to synchronize with the motion scheduler. A path owns one timeout and a single motion slot, including its optional pivot phases. Commands stop when their timeout, cancellation, competition-mode change or exit condition occurs. Returning from these void methods does not certify that a target was reached; check the measured pose if subsequent logic depends on position.

Test these APIs in an obstacle-free space at low speed before increasing power or attempting tight turns. PlusLib's host and build tests do not certify field accuracy. A well-calibrated odometry system, measured stopping distance, competition-safe mechanical design, and repeatable tests on your own drivetrain are essential.
