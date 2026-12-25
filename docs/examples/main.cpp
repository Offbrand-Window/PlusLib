/*
 * PlusLib 0.2.0 | A commented VEX V5 / PROS practice main.cpp
 *
 * Start here: copy THIS FILE to src/main.cpp in a blank practice project, not
 * into the library or over a working robot program. PROS supplies main(); you
 * supply the five callbacks below. Keep your project's generated main.h.
 * Back up first. PlusLib and LemLib must not be installed side by side.
 *
 * In the project terminal (PROS 4.2.1 or 4.2.2):
 *   pros c add-depot PlusLib https://raw.githubusercontent.com/Offbrand-Window/PlusLib/refs/heads/main/depot/stable.json
 *   pros c apply PlusLib@0.2.0
 *   pros make
 *
 * As downloaded, the program prints a simulated mechanism example to the PROS
 * terminal. It does not construct robot hardware or drive. Nothing here runs
 * as a match autonomous. Use a separate practice slot; do not submit this
 * AI-authored example as student competition code.
 *
 * Reading order: 1. hardware  2. feedback  3. motions  4. mechanism  5. callbacks.
 */
#include "main.h"
#include "pluslib/api.hpp"  // Also compatible: "lemlib/api.hpp" and lemlib::.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

// Optional legacy path file. Leave this 0 for the standalone, asset-free build.
// To compile the asset recipe, add a valid exported LemLib path at
// static/practice.txt, set this to 1 and rebuild. ASSET belongs at file scope.
#ifndef PLUSLIB_EXAMPLE_HAS_ASSET
#define PLUSLIB_EXAMPLE_HAS_ASSET 0
#endif
#if PLUSLIB_EXAMPLE_HAS_ASSET
ASSET(practice_txt);
#endif

namespace {
// 1. HARDWARE. Do not enable this until the physical configuration below is
// YOURS. Pick ONE short exercise and mark its starting pose on an empty floor.
// Initially leave motion disabled even after configuring hardware: move the
// bot by hand and check the Brain's X/Y/heading readout before enabling it.
constexpr bool kHardwareConfigured = false;
constexpr bool kEnableMotion = false;
constexpr bool kUseTrackingWheels = false; // true only if both sensors below exist
constexpr bool kScheduleGains = false;     // fixed gains first; see section 2
enum class Test { forward, reverse, point, pose, pointsPath, posePath,
                  lockedCorners, turnHeading, turnPoint, swingHeading, swingPoint };
constexpr Test kTest = Test::forward;

// All ports, dimensions, offsets and gains are EXAMPLES, not measurements.
// Positive command on each group must roll that side FORWARD. A negative port
// reverses a motor, not the whole robot. Replace the lists with your own ports.
// Motor cartridge = blue 600 RPM. Wheel RPM = cartridge RPM × driving gear
// teeth / driven gear teeth. Here 600 × 36/60 = 360; use YOUR gearing.
struct Robot {
    pros::Controller controller{pros::E_CONTROLLER_MASTER};
    pros::MotorGroup left{{-1,-2}, pros::MotorGearset::blue};
    pros::MotorGroup right{{3,4}, pros::MotorGearset::blue};
    pros::Imu imu{5};
    // Optional example: rotation sensors in smart ports 6/7. Odom ignores
    // these wheels unless kUseTrackingWheels is true. At zero heading, a
    // forward push should increase displayed Y. With a horizontal tracker,
    // a rightward push should increase displayed X (its raw wheel distance
    // DECREASES to the right). Flip that sensor's port sign if reversed.
    pros::Rotation verticalEncoder{6}, horizontalEncoder{7};
    // Tracking diameter in inches; offset is from center of rotation.
    // Vertical wheel: left negative / right positive. Horizontal: back
    // negative / front positive. Gear ratio defaults to 1 for direct drive.
    pluslib::TrackingWheel vertical{&verticalEncoder, pluslib::Omniwheel::NEW_275, -2.5f};
    pluslib::TrackingWheel horizontal{&horizontalEncoder, pluslib::Omniwheel::NEW_275, -4.0f};
    pluslib::Drivetrain drive{&left, &right,
        11.0f, // track width: center of left tire to center of right tire, inches
        pluslib::Omniwheel::NEW_325, 360, // loaded wheel diameter, free wheel RPM
        2.0f}; // horizontal drift: turning/slip tuning parameter, not a distance
    pluslib::OdomSensors sensors{
        kUseTrackingWheels ? &vertical : nullptr, nullptr,     // vertical 1, 2
        kUseTrackingWheels ? &horizontal : nullptr, nullptr,   // horizontal 1, 2
        &imu};
    // Null vertical slots use drive encoders. A null horizontal slot does not
    // measure sideways slip: do not expect a hand push sideways to show up.
    // Starting at 0 degrees, north is +Y; east is +X; clockwise is positive.

    // 2. FEEDBACK. Start with fixed gains on your robot. kP responds to present
    // error, kD damps motion, kI helps persistent bias. Start kI at zero. Tune
    // lateral translation and angular turning separately. These are examples.
    // Optional rows are {magnitude, kP, kI, kD}. Use distinct, finite,
    // nonnegative magnitudes in inches for distance and degrees for angle.
    pluslib::GainSchedule distanceTable{
        {{6, 6, 0, 3}, {12, 7, 0, 4}, {24, 8, 0, 5}},
        pluslib::GainScheduleMode::MotionSetpoint};
    pluslib::GainSchedule angleTable{
        {{0, 2, 0, 4}, {30, 2.5f, 0, 5}, {90, 3, 0, 6}},
        pluslib::GainScheduleMode::ErrorMagnitude};
    // MotionSetpoint selects gains for a phase from its initial magnitude;
    // ErrorMagnitude blends by remaining |error| each control tick.
    // Halfway from 12 to 24 in, the example distance gains are (7.5, 0, 4.5).
    // Beyond the end rows gains clamp, not extrapolate. To add distances,
    // tune each as a fixed controller, add its row, then test the midpoints.
    // An empty or invalid table uses the first three fixed gains below.
    pluslib::ControllerSettings lateral{
        7, 0, 4,     // kP, kI, kD
        3,           // integral accumulation window (inches)
        0.5f, 100,   // settle within 0.5 in continuously for 100 ms, OR
        1.5f, 300,   // within 1.5 in continuously for 300 ms
        5,           // slew: cap change in command per update where supported
        kScheduleGains ? distanceTable : pluslib::GainSchedule{}};
    pluslib::ControllerSettings angular{
        2.5f, 0, 5,  // gains for turning, not shared with translation
        3,           // integral window in degrees
        1, 100,      // small error (degrees), dwell time (ms)
        3, 300,      // large error (degrees), dwell time (ms)
        5, kScheduleGains ? angleTable : pluslib::GainSchedule{}};
    // You may omit the final schedule argument entirely for a fixed PID.
    // Options are copied when the chassis is built; configure them BEFORE it.
    // Optional drive curves are for driver input (deadband, minimum output,
    // exponential gain). They do not replace either autonomous PID.
    pluslib::ExpoDriveCurve throttle{3, 0, 1.019f}, steer{3, 0, 1.019f};
    pluslib::Chassis chassis{drive, lateral, angular, sensors, &throttle, &steer};
};
Robot& robot() {
    static Robot instance; // sensors, curves and groups outlive async motions
    return instance;
}
std::atomic<bool> ready{false};

// 3. MOTIONS. These are independent ruler/angle tests, NOT one long route.
// Place the robot back at the marked origin facing +Y before each run.
// timeout is milliseconds for an entire active command. maxSpeed is the
// motor-command ceiling on the 0..127 scale, not velocity in inches/second.
// All enabled demos use async=true so opcontrol can observe button release.
constexpr int timeoutMs = 2500;
constexpr int cap = 35;
void startOneTest(pluslib::Chassis& c) {
    switch (kTest) {
    case Test::forward:
        // Move relative to measured start, along ABSOLUTE heading 0 (+Y).
        // Order: inches, field degrees, timeout, options, async, heading lock.
        c.moveDistance(6, 0, timeoutMs, {.maxSpeed=cap}, true, true);
        break;
    case Test::reverse:
        // Holding heading 0, roll backward 6 inches. Negative distance OR
        // .forwards=false selects reverse; setting both does not cancel it.
        c.moveDistance(-6, 0, timeoutMs, {.maxSpeed=cap}, true, true);
        break;
    case Test::point:
        // Absolute XY, not delta XY. Lock pivots to the line BEFORE driving it.
        c.moveToPoint(2, 6, timeoutMs, {.maxSpeed=cap, .headingLock=true}, true);
        break;
    case Test::pose:
        // Absolute XY plus desired final body heading. Unlocked boomerang can
        // curve into the pose. lead sets how far to lead the approach; optional
        // horizontalDrift overrides drivetrain drift for this move.
        c.moveToPose(3, 10, 30, timeoutMs, {.lead=0.6f, .maxSpeed=cap}, true);
        break;
    case Test::pointsPath:
        // Ordered {x,y} list; do not need an external path file. Larger
        // lookahead smooths/cuts corners; smaller tracks tightly but can hunt.
        c.moveToPath({{0,4}, {2,8}, {5,10}}, timeoutMs,
                     {.maxSpeed=cap, .lookahead=4}, true);
        break;
    case Test::posePath:
        // Ordered {x,y,heading}; headings shape curve tangents, not a promise
        // to stop at every point. Repeat XY with a new heading to request a
        // pivot at that waypoint. Final heading settles within the one timeout.
        c.moveToPosePath({{0,4,0}, {3,10,45}}, timeoutMs,
                         {.maxSpeed=cap, .lookahead=4}, true);
        break;
    case Test::lockedCorners:
        // Pre-align, drive a straight leg, stop to align for the next leg.
        // A tank cannot strafe to recover a sideways shove at constant yaw.
        c.moveToPath({{0,5}, {4,5}}, timeoutMs, {.maxSpeed=cap}, true, true);
        break;
    case Test::turnHeading:
        c.turnToHeading(30, timeoutMs, {.maxSpeed=cap}, true); // shortest turn
        break;
    case Test::turnPoint:
        c.turnToPoint(3, 6, timeoutMs, {.forwards=true, .maxSpeed=cap}, true);
        break;
    case Test::swingHeading:
        // Unlike a turn in place, a swing keeps the specified side locked.
        c.swingToHeading(30, pluslib::DriveSide::LEFT, timeoutMs, {.maxSpeed=cap}, true);
        break;
    case Test::swingPoint:
        c.swingToPoint(3, 6, pluslib::DriveSide::RIGHT, timeoutMs, {.maxSpeed=cap}, true);
        break;
    }
    // Point, pose and both path calls default to unlocked; .headingLock=true
    // OR the trailing true enables lock. moveDistance defaults to locked;
    // set trailing false AND leave .headingLock false for ordinary point steering.
    // Use .minSpeed=0 (default) for settling. Nonzero minSpeed + earlyExitRange
    // permits an early exit (inches for translation, degrees for turns).
    // Keep designated fields in their header declaration order.
}

// Timing reference ONLY (not invoked). false in the async slot blocks until
// that command finishes. With true, waitUntil(3) waits for 3 in of progress
// on a translation OR the motion ending, not 3 inches remaining. Never put
// a blocking wait on the same loop responsible for monitoring a stop button.
[[maybe_unused]] void timingRecipe(pluslib::Chassis& c) {
    c.moveToPoint(0, 6, timeoutMs, {.maxSpeed=cap}, true);
    c.waitUntil(3);
    c.waitUntilDone();
    const auto actual = c.getPose();
    std::printf("End: %.2f, %.2f, %.1f deg\n", actual.x, actual.y, actual.theta);
    // Completion may also mean cancellation or timeout. Check the final pose.
    // cancelMotion() targets the active motion; cancelAllMotions() also clears
    // queued work. Do not mix joystick writes with an active chassis motion.
}
#if PLUSLIB_EXAMPLE_HAS_ASSET
[[maybe_unused]] void assetRecipe(pluslib::Chassis& c) {
    // Asset, lookahead inches, timeout ms, forwards, async, heading lock.
    // Unlocked follow uses speeds authored in the file; no maxSpeed argument.
    c.follow(practice_txt, 6, timeoutMs, true, false, false);
}
#endif
[[maybe_unused]] void driverRecipes(pluslib::Chassis& c, int leftY, int rightY, int rightX) {
    // Choose just ONE per ~10 ms driver iteration, not all three at once.
    // Raw controller axes are -127..127. No driver drive loop is armed here.
    c.arcade(leftY, rightX);      // forward/back and steering
    // c.tank(leftY, rightY);    // one stick for each side
    // c.curvature(leftY,rightX);// turn curvature while driving
    (void)rightY;
}

// 4. STANDALONE MECHANISM PID. This example needs no motor and no robot.
// A mechanism uses its own sensor, units, gains, timeout and output limits;
// chassis controller gains should not be copied to a lift or arm.
void previewMechanismPid() {
    pluslib::GainSchedule byTravel{{{0,1,0,0.5f}, {30,2,0,0.75f}},
                                    pluslib::GainScheduleMode::MotionSetpoint};
    pluslib::PID pid{1, 0, 0.5f, 3, true}; // fixed P/I/D, windup range, reset I on sign flip
    pid.setGainSchedule(byTravel);          // optional; only change while idle
    constexpr float target = 35, start = 5;
    pid.reset(target-start);                // latch 30 degrees ONCE for this move
    for (float measured : {5.f, 15.f, 30.f, 35.f}) { // four illustrative samples
        const float raw = pid.update(target-measured); // signed error in degrees
        const float bounded = std::clamp(raw, -25.f, 25.f);
        std::printf("sensor %.1f deg -> command %.2f (not applied)\n", measured, bounded);
    }
    // In real hardware the caller samples at a consistent period (e.g. 10 ms);
    // this PID takes no dt. Changing period changes effective I and D. Never
    // reset every sample. Handle limits, stops and sensor faults yourself.
}

// 5. PROS CALLBACKS. The safety gate is deliberately outside motion code.
bool motorsPresent(const pros::MotorGroup& group) {
    // Signed port numbers encode reversal, not physical port identity.
    const auto ports = group.get_port_all();
    if (ports.empty()) return false;
    for (const auto port : ports) {
        const int n = port < 0 ? -int(port) : int(port);
        if (n < 1 || n > 21 || pros::Device::get_plugged_type(n) != pros::DeviceType::motor)
            return false;
    }
    return true;
}
bool devicesPresent(Robot& r) {
    return motorsPresent(r.left) && motorsPresent(r.right) && r.imu.is_installed()
        && (!kUseTrackingWheels || (r.verticalEncoder.is_installed() && r.horizontalEncoder.is_installed()));
}
bool canPractice(Robot& r) {
    return !pros::competition::is_connected() && !pros::competition::is_disabled()
        && r.controller.is_connected() == 1 && r.controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) == 0;
}
bool held(Robot& r) {
    return canPractice(r) && r.controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) == 1;
}
void stop(Robot& r) {
    r.chassis.cancelAllMotions();
    r.chassis.waitUntilDone(); // join canceled work before issuing a final zero
    r.left.move(0);
    r.right.move(0);
}
} // namespace

void initialize() {
    previewMechanismPid(); // arithmetic only; view using the PROS terminal
    if (!kHardwareConfigured) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Dry run: no hardware or drive");
        return;
    }
    auto& r = robot();
    // Keep the chassis stationary while the IMU calibrates. Sensor failure
    // should not turn this IMU-based exercise into an accidental wheel-only run.
    if (!devicesPresent(r)) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Check device ports; motion disabled");
        return;
    }
    r.chassis.calibrate();
    if (!std::isfinite(r.imu.get_heading()) || r.imu.is_calibrating()) {
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IMU not ready; motion disabled");
        return;
    }
    r.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    r.chassis.setPose(0, 0, 0); // sets the estimator, it does NOT move the robot
    ready.store(true);
}
void disabled() { if (ready.load()) stop(robot()); }
void competition_initialize() {}
void autonomous() {} // deliberately empty: this is not a competition routine
void opcontrol() {
    if (!ready.load()) return;
    auto& r = robot();
    bool sawRelease = false; // a button held before entering cannot start a test
    while (true) {
        auto pose = r.chassis.getPose(); // inches, inches, degrees clockwise from +Y
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "X %5.1f Y %5.1f H %5.1f", pose.x, pose.y, pose.theta);
        if (canPractice(r) && r.controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) == 0)
            sawRelease = true;
        if (!canPractice(r)) sawRelease = false;
        if (kEnableMotion && sawRelease && held(r)) {
            sawRelease = false;
            // Manually park on the origin mark facing north before pressing A.
            // Hold A throughout one test. Release A, press B, or disconnect to
            // cancel from this loop. Always keep access to the Brain stop control.
            if (!devicesPresent(r) || !std::isfinite(r.imu.get_heading()) ||
                !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
                stop(r);
                pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Device fault; restart after repair");
                return;
            }
            r.chassis.setPose(0, 0, 0);
            startOneTest(r.chassis);
            const auto started = pros::millis();
            while (held(r) && pros::millis() - started < timeoutMs && r.chassis.isInMotion())
                pros::delay(10);
            stop(r);
        }
        pros::delay(20);
    }
}
