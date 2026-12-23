# Software-only motion checks

From the project root, run `python3 tests/host/run.py` with a C++23 compiler (`CXX=clang++` to select one). Use `SANITIZE=1` for the address/undefined-behavior sanitizers. Build products go into a temporary folder. This does not connect to a robot.

These tests compile the **actual public chassis header and motion implementations**, PID, exit conditions, timer and dispatch. Test-only stand-ins supply the motor groups, external odometry and virtual time. The differential-drive plant has a 12-inch track and zero slip and integer motor commands. Most cases use ideal wheel response; one sweep adds 40 ms actuator lag and up to ±1.5% wheel-gain mismatch. A cooperative native worker thread pauses at delay boundaries, allowing the calling thread to drop temporary inputs or cancel a move. This tests the real dispatch code but is not a PROS scheduling or concurrency proof.

Passes demonstrate software behavior for the test cases, not physical accuracy, peak speed, or repeatability. On a V5, verify motor orientation, measure track width and wheel diameter, calibrate odometry, then tune the standard LemLib controllers. Start clear of people with a low power cap. Mark 24-inch straight, reverse and curved courses; perform multiple runs at low and competition speeds. Measure actual lateral error, final position/heading and duration, both directions and across normal battery/traction conditions. Verify cancellation, watchdog timeout and disabled-mode stops before increasing speed. Do not infer field performance from the ideal model.

## Suggested on-field acceptance run

1. Pick pass criteria from the clearance your routine actually needs (position, heading, cross-track deviation, and time budget). Mark the start and endpoints with tape and measure independently of the robot's own odometry.
2. Run the same 24-inch locked forward and reverse moves from 0°, 90°, and a small misalignment. During initial alignment, the center of the chassis should not intentionally translate; during travel, compare the chassis center to the marked line. A sideways push cannot be eliminated by holding heading alone.
3. Run a corner path and its reverse. Check corner clearance and final heading separately. Shorter lookahead or slower speed can help clearance; don't use an intermediate spline tangent as an exact stop-and-face constraint.
4. Repeat the match-relevant course at least 10 times at the target speed. Record start/end poses, signed longitudinal and cross-track error, heading error, elapsed time, battery state, and success/timeout. Review worst case and the spread, not just the best run. Repeat after the battery/traction changes. Increase speed only when the lower-speed run meets your criteria.
