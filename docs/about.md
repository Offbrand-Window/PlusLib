# About PlusLib

PlusLib controls autonomous motion for differential-drive VEX V5 robots built with PROS. Define a route in field coordinates, choose how the chassis approaches each target, and tune the controller for your drivetrain.

## Choosing a motion

- To drive a known distance, use [`moveDistance`](./tutorials/6_lateral_motion.md#move-distance). For example, a negative distance backs the robot up.
- To follow several waypoints, use [`moveToPath`](./tutorials/7_pure_pursuit.md#coordinate-paths). Use [`moveToPosePath`](./tutorials/7_pure_pursuit.md#pose-paths) when the direction the robot faces at a waypoint matters.
- To drive a straight leg rather than steer through a curve, use [heading lock](./tutorials/6_lateral_motion.md#hold-a-straight-line-with-heading-lock). A tank drive must align with the leg before driving it; it cannot move sideways while holding its heading.

Start with [fixed PID gains](./tutorials/4_pid_tuning.md) on your own robot. If one set of gains settles cleanly on short moves but overshoots on long ones, [gain scheduling](./tutorials/4_pid_tuning.md#optional-gain-scheduling) lets you tune those ranges separately.

## Attribution and license

**Project credit: Bird’s Aren’t Real (RECF Team 3796B).**

PlusLib builds on [LemLib 0.5.6](https://github.com/LemLib/LemLib/tree/v0.5.6), created by Liam Teale and the LemLib contributors. The original code and documentation are distributed under the [MIT license](https://github.com/Offbrand-Window/PlusLib/blob/main/LICENSE). PlusLib is independently maintained, not an official release of LemLib or PROS.
