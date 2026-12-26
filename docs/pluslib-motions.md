# PlusLib motions: paths, heading lock and distance

The standard chapters now cover these features directly: [Lateral Motion](tutorials/6_lateral_motion.md), [Pure Pursuit](tutorials/7_pure_pursuit.md), and [Motion Chaining](tutorials/8_motion_chaining.md). This page is a combined reference for existing bookmarks and advanced route-planning details.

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

## Override options for one waypoint

The options after the timeout are the defaults for the whole path. To change one leg, put a second options block **inside the destination waypoint**. Its fields apply on the way **to** that coordinate, not after passing it. At the next coordinate PlusLib starts from the path defaults again.

```cpp
chassis.moveToPath({
    {0, 12},                                  // path defaults: 90 max, 7.5 in lookahead
    {12, 24, {.maxSpeed = 45, .lookahead = 4}}, // slower, tighter approach
    {24, 36}                                  // back to 90 max and 7.5 in
}, 5000, {.maxSpeed = 90}, false);
```

All six options in the table above can be overridden individually. For example, `{.forwards = false}` backs into that waypoint without changing its speed cap. Omitting `minSpeed` inherits it; setting `.minSpeed = 0` explicitly removes an inherited minimum. A waypoint with no block (or an empty block) inherits everything. If you specify multiple fields using C++ designated initializers, use the declaration order shown in the table.

**When settings change:** On a coordinate path, normal speed and lookahead overrides follow progress along the current leg. They do not stop the chassis at the waypoint, and looking ahead beyond a corner does not switch to the next leg’s speed early. Consecutive identical coordinates have no new leg, so their overrides are ignored. Use a pose path to request a pivot at the same location.

**Early exit:** A path-level `earlyExitRange` applies at the end of the route, not at every waypoint. For an intentional early handoff at an intermediate waypoint, give **that waypoint** a positive `earlyExitRange` and a nonzero effective `minSpeed`. For example, `{12, 24, {.minSpeed = 15, .earlyExitRange = 2}}` can end its approach within 2 inches and begin the next leg from the robot’s measured location. This can involve a stop and realignment; it does not guarantee a fly-through at speed.

The path-level `.headingLock` and trailing `heading_lock` flag still select straight legs by default if either is true. A waypoint can explicitly set `.headingLock = false` to use pursuit just for its approach. Switching direction or entering a locked leg can require stopping and aligning. All legs, including their pivots, share the original timeout.

## Waypoints with a heading

```cpp
chassis.moveToPosePath({{0, 18, 0}, {12, 30, 70}, {30, 35, 90}},
                       6500, {.maxSpeed = 75, .lookahead = 5.0f}, false);
```

Each row is `{x, y, theta}` or `{x, y, theta, overrides}`. The route is generated with cubic Hermite curves: the curve goes through the coordinate knots, and each waypoint theta shapes its travel tangent into and out of that knot. The heading is the desired **body orientation**, so backward travel reverses the path tangent relative to that orientation. The same heading at the next location can be carried through continuously. At the final point, a stationary rotation settles the requested body heading under the same overall timeout.

The path-following robot may round an intermediate knot or heading. The path reference contains the desired heading, but actual error depends on lookahead, controller tuning, available grip and turning radius. A tank drive cannot satisfy an arbitrary heading while translating sideways. Large heading changes on a very short route may make the trajectory impractical; design feasible curves with space and test them slowly.

For an intentional stop and pivot at a waypoint, repeat its location with a different heading:

```cpp
chassis.moveToPosePath({{0, 18, 0}, {0, 18, 90}, {24, 18, 90}},
                       6500, {.maxSpeed = 60}, false);
```

Distinct locations normally use a continuous curve without resetting the controller at each knot. Repeating a position with a distinct theta finishes the current run, turns in place and begins the next run. Each segment is sampled finely (approximately 1.5 inches maximum between samples); PlusLib bounds the generated route size to 4096 points. Oversize generated geometry is not executed.

## Choose a natural heading

Use `pluslib::pose::natural` instead of a number when you want the route geometry to choose which way the **robot** should face. You can mix natural and explicit headings, and set options on either kind of waypoint:

```cpp
// Robot starts at (0, 0), facing +Y.
chassis.setPose(0, 0, 0);
chassis.moveToPosePath({
    {0, 24, pluslib::pose::natural, {.maxSpeed = 55}},
    {24, 24, 90}  // finish facing +X
}, 5000, {.maxSpeed = 85}, false);
```

Here the route goes north into `(0, 24)` and east out of it. Halfway between those directions is **45°**: PlusLib uses that heading to shape the curve through the waypoint rather than asking you to guess a number. Each neighboring direction is normalized first, so a long incoming leg does not drown out a short outgoing one. PlusLib accounts for the forward/reverse setting of each leg before blending: when backing up, body heading is opposite travel. Repeated locations are skipped when looking for distinct neighbors. If both adjacent legs are heading-locked, PlusLib aims the chassis along the outgoing leg at the corner instead of turning to a halfway heading and then turning again. On an unlocked U-turn where the body directions are effectively opposite, it keeps the incoming direction at arrival and pivots toward the outgoing leg; there is no unique halfway direction. An explicit numeric heading still takes precedence at its own waypoint. This is a local choice of tangent, not a shortest-time planner or a guarantee of a measured heading at an intermediate point. Use a numeric heading when orientation matters more than blending the turn.

A final waypoint uses the incoming direction. If the first waypoint is already at the start, natural uses the outgoing direction when available. With no distinct neighbor in either direction it retains the current or last resolved heading. A **single** `moveToPose` likewise chooses its heading from the measured start to the target when the queued motion begins:

```cpp
// From (0, 0), target (24, 0): face 90° forward, or 270° backing up.
chassis.moveToPose(24, 0, pluslib::pose::natural, 2500,
                   {.forwards = false, .maxSpeed = 55}, false);
```

A single pose command cannot see where a later command plans to go. If the turn should anticipate the next waypoint, put both waypoints in **one** `moveToPosePath` call. If the single target is already at the robot's location, there is no approach bearing; natural keeps the current heading. Use the named constant only in the target heading of `moveToPose` or `moveToPosePath`, not for odometry or a distance-drive bearing.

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
