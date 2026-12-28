// Install/link fixture for a clean V5 project. It never initializes motors.
// The volatile pointer keeps calls visible to the linker; it remains null.
#include "main.h"
#include "pluslib/api.hpp"
#include "lemlib/api.hpp"
#include <type_traits>

ASSET(example_txt);
static_assert(std::is_same_v<lemlib::Chassis, pluslib::Chassis>);
static pluslib::Chassis* volatile chassisUnderTest = nullptr;

void initialize() {}

void disabled() {}

void competition_initialize() {}

void opcontrol() {}

void autonomous() {
    auto* ptr = chassisUnderTest;
    if (ptr == nullptr) return;
    auto& c = *ptr;
    if (!c.setStallPolicy({.windowMs = 250, .retryPauseMs = 150})) return;
    pluslib::enableTelemetry();
    auto profile = pluslib::Trajectory::plan({{0, 0, 0}, {0, 24, 0}, {12, 36, 90}}, 12);
    c.followTrajectory(profile, 5000, {}, true);
    if (c.waitForTravel(5)) c.waitUntilDone();
    if (c.lastMotionResult() == pluslib::MotionResult::Reached) pluslib::writeTelemetry(stdout, 32, true);
    pluslib::enableTelemetry(false);
    pluslib::WallConfig walls;
    walls.sensors = {{{11, 0, 6, 0}, {12, 6, 0, 90}, {13, 0, -6, 180}, {14, -6, 0, -90}}};
    if (pluslib::enableWallLocalization(walls)) {
        if (pluslib::setWallSensorMask(3) && pluslib::startRelocalization()) {
            if (pluslib::getRelocalization().ready && pluslib::applyRelocalization()) c.waitUntilDone();
            pluslib::cancelRelocalization();
        }
        const auto stats = pluslib::getWallStats();
        if (stats.enabled) pluslib::disableWallLocalization();
    }
    pluslib::AutoGrab grab(60, 100);
    pluslib::LiftCalibration lift {500, 100, 16};
    if (grab.update(50) && lift.height(300)) return;
    const pluslib::GainSchedule distanceTable({{0, 8, 0, 4}, {12, 9, 0, 4}, {24, 10, 0, 5}},
                                              pluslib::GainScheduleMode::MotionSetpoint);
    const pluslib::GainSchedule angleTable({{0, 2, 0, 4}, {90, 3, 0, 5}}, pluslib::GainScheduleMode::ErrorMagnitude);
    // Both the original fixed and extended scheduled settings compile.
    pluslib::ControllerSettings linear(8, 0, 4, 3, .5f, 100, 1.5f, 250, 8, distanceTable);
    pluslib::ControllerSettings original(2, 0, 4, 3, 1, 100, 3, 250, 8);
    pluslib::PID standalone(8, 0, 4, 3, true, linear.gainSchedule);
    standalone.reset(18);
    standalone.setMotionSetpoint(12);
    volatile float command = standalone.update(6);
    const auto gains = standalone.getGainSchedule().gainsAt(18);
    if (command == gains.kP) standalone.reset();
    c.lateralPID.setGainSchedule(distanceTable);
    c.angularPID.setGainSchedule(angleTable);
    c.moveToPoint(0, 12, 1000);
    c.moveToPose(4, 24, 15, 1200, {}, false);
    c.moveToPoint(4, 36, 1500, {.maxSpeed = 60, .headingLock = true}, false);
    c.moveToPose(4, 48, 0, 1600, {}, false, true);
    c.moveToPath({{4, 54}, {10, 64}}, 2000, {.maxSpeed = 75, .lookahead = 6}, false);
    c.moveToPosePath({{12, 72, 0}, {24, 84, 90}}, 3000, {}, false);
    c.moveToPath({{0, 12, {.maxSpeed = 40}}, {12, 24, {.lookahead = 5}}}, 3500, {.maxSpeed = 90}, false);
    c.moveToPose(18, 24, pluslib::pose::natural, 3000, {}, false);
    c.moveToPosePath({{20, 26, pluslib::pose::natural, {.forwards = false, .minSpeed = 0}}, {28, 32, 90}}, 4000,
                     {.maxSpeed = 75}, false);
    std::vector<pluslib::PosePathPoint> overrides {{0, 10, pluslib::Pose::natural, {.headingLock = false}}};
    c.moveToPosePath(overrides, 1000, {}, false, true);
    std::vector<lemlib::Pose> legacy {{16, 24, 90}};
    c.moveToPosePath(legacy, 2500, {}, false);
    c.moveDistance(12, 90, 1200, {}, false, true);
    c.moveDistance(-4, 90, 1000, {}, true, false);
    c.follow(example_txt, 6, 3000, true, false);
    c.follow(example_txt, 6, 3000, true, false, true);
    c.waitUntilDone();
}
