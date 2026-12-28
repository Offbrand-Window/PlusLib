# Distance sensors and wall localization

Use a wall measurement to correct drift while driving. The resulting pose goes straight to `chassis.getPose()` and the existing motion controllers. You can use motor encoders and an IMU or keep your tracking wheels. No extra polling task is needed.

## What 21510R described

These notes summarize the English auto-captions of *21510R World Record Robot Explanation*.

| Video | What the team does | PlusLib support |
| --- | --- | --- |
| [7:49–8:06](https://www.youtube.com/watch?v=i-NWkBQQBVo&t=469s) | Detect a Pinnacle near the claw, close it, then raise it slightly to avoid dragging. | `AutoGrab` triggers a pickup routine. |
| [8:27–9:19](https://www.youtube.com/watch?v=i-NWkBQQBVo&t=507s) | Use motor encoders and inertial sensing. Four outward sensors measure wall ranges. Trigonometry accounts for a robot facing slightly away from square. | `WallMode::Reset` replaces the measured coordinate while retaining heading. |
| [9:22–9:47](https://www.youtube.com/watch?v=i-NWkBQQBVo&t=562s) | Repeat corrections during the match-loader approach so drift does not accumulate through the drive. | Enable ranging for that motion, then disable it. |
| [9:49–10:22](https://www.youtube.com/watch?v=i-NWkBQQBVo&t=589s) | Measure the cascade's final stage close to the end effector to account for slack. | `LiftCalibration` converts a separate range reading into height. |

The EKF is an additional PlusLib option. The team described repeated resets. They did not give tuning constants, ports or exact mount dimensions. Every number in the examples is illustrative.

## Install the 0.4.0 build

Use a backed-up PROS 4.2.1 or 4.2.2 project. Remove LemLib first if installed, since the libraries share symbols. With the compiled ZIP, run these commands in the robot project and rebuild every source file.

```sh
pros c fetch "/path/to/PlusLib@0.4.0.zip"
pros c apply PlusLib@0.4.0
pros make clean
pros make
```

## Measure and configure

1. Measure the inside wall coordinates in the same field frame as `chassis.setPose`. Defaults are ±72 inches on both axes. For a corner origin, set `minX` and `minY` to zero and enter the measured opposite wall coordinates.
2. Measure each sensor's optical face from the odometry center in inches. Right and forward are positive. Yaw is clockwise from the robot's nose. Use zero for an unused port.
3. Calibrate the chassis and set its known starting pose once. Run the example only when the robot has a clear view of the intended walls. Use your own approach coordinates and port assignments.

```cpp
#include "pluslib/api.hpp"

bool approachLoader(pluslib::Chassis& chassis) {
    pluslib::WallConfig cfg;
    // Each row gives port, right, forward, yaw in degrees and range sigma in inches.
    cfg.sensors[0] = {11,  0,  6,   0, 1.0f};
    cfg.sensors[1] = {12,  6,  0,  90, 1.0f};
    cfg.sensors[2] = {13,  0, -6, 180, 1.0f};
    cfg.sensors[3] = {14, -6,  0, -90, 1.0f};
    cfg.mode = pluslib::WallMode::ExtendedKalman; // or WallMode::Reset
    cfg.periodMs = 50;
    if (!pluslib::enableWallLocalization(cfg)) return false;
    chassis.moveToPoint(48, 54, 2000, {.maxSpeed = 45}, false);
    pluslib::disableWallLocalization();
    return true; // configuration succeeded, motion may still have timed out
}
```

The final `false` makes the drive blocking while the odometry task continues to sample. For async motion, call `chassis.waitUntilDone()` before disabling. Also disable localization in your competition `disabled()` hook if a mode change can interrupt the routine. If a loader blocks the front beam, leave that port at zero and use a clear side wall for lateral alignment.

Settings are copied into the library's shared odometry system. One to four distinct V5 ports are supported. An invalid configuration returns false and keeps the last valid setup. Successful configuration clears counters. Calling `setPose` resets uncertainty and schedules a fresh sample. Disabling retains the current pose and counters. Check `pluslib::getWallStats().accepted[i]` and `.rejected[i]` by sensor slot.

## How to tune it

For a forward sensor centered 6 inches ahead of the robot, a range of 20 inches at 15° from +Y puts the center at `maxY - (6 + 20) * cos(15°)`. The general calculation rotates both mounting offsets and the beam. A single wall primarily constrains one axis. Use perpendicular walls for both coordinates.

- **Reset** applies the full perpendicular correction. When several sensors measure the same axis, the last accepted slot wins.
- **ExtendedKalman** predicts X, Y and heading with the existing odometry increments. It carries a 3×3 covariance, uses each beam's predicted wall range and heading derivative, and rejects residuals beyond three standard deviations. The Joseph update keeps the covariance symmetric. Heading is continuous across full turns.
- **Noise** starts at 2 inches and 2 degrees of uncertainty. Increase a sensor's `sigma` to reduce its weight. Estimate it from repeated measurements at operating range. Increase `positionNoise` or `turnNoiseDeg` if actual travel or turning adds more drift. The filter includes a small time allowance for drift while stationary.
- **Rejection** defaults to 30–2000 mm, a confidence threshold of 10 above 200 mm, a 30° maximum incidence angle, a 3-inch corner margin and a 6-inch maximum perpendicular error. The [V5 sensor specifications](https://kb.vex.com/hc/en-us/articles/360050696511-Using-the-Distance-Sensor-with-VEX-V5) give the physical range and accuracy. A nearby object at a plausible distance can still look like a wall. Limit corrections to clear portions of the route.

First check one sensor at a known pose, then at ±15°. Block the beam and check the rejection counter. Repeat a slow approach with localization off, with resets, and with the EKF. Compare the final position to tape marks and watch for any jumps before increasing speed. A poor starting pose outside the gate needs a manual `setPose` at a known location.

## Claw and cascade lift

Use separate sensors for the claw and lift. The following example accepts your own claw and lift functions. Call it on fresh readings while armed for pickup. The lift controller must enforce its own travel limits, timeout, and stop behavior for invalid feedback.

```cpp
#include "main.h"
#include "pluslib/api.hpp"

pluslib::AutoGrab pickup(60, 100, 3); // near mm, clear mm, consecutive samples
pluslib::LiftCalibration lift{500, 100, 16}; // bottom mm, top mm, travel inches

void checkPickup(pros::Distance& clawSensor, pros::Distance& liftSensor,
                 void (*closeClaw)(), void (*requestHeight)(float)) {
    if (!pickup.update(clawSensor.get())) return;
    closeClaw();
    pros::delay(150); // tune for claw travel, run only in a mechanism task
    const auto height = lift.height(liftSensor.get());
    if (height && *height + 1.0f <= lift.travelInches) requestHeight(*height + 1.0f);
}
```

The trigger fires once after three consecutive readings at or below 60 mm. Three readings at or above 100 mm rearm it. Invalid readings interrupt the count. If an empty claw always sees open space, call `pickup.reset()` when your release routine verifies the claw is empty. The lift mapping assumes linear travel and accepts either direction. A missing target, invalid calibration or reading beyond the calibrated endpoints returns an empty optional.
