// Real odometry loop with synthetic wheel, IMU and V5 range data.
#include "pros_mock.hpp"
#include "pros/distance.h"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/distance.hpp"

namespace sim {
unsigned now;
float travel;
int ranges[22], confidence = 63, reads;

void tick(unsigned ms) { now += ms; }

void drive(bool, double) {}
} // namespace sim

int32_t pros::c::distance_get(uint8_t port) {
    ++sim::reads;
    return sim::ranges[port];
}

int32_t pros::c::distance_get_confidence(uint8_t) { return sim::confidence; }

namespace lemlib {
TrackingWheel::TrackingWheel(pros::MotorGroup* m, float d, float o, float r)
    : diameter(d),
      distance(o),
      rpm(r),
      motors(m) {}

float TrackingWheel::getDistanceTraveled() { return sim::travel; }

float TrackingWheel::getOffset() { return distance; }

int TrackingWheel::getType() { return 1; }

void TrackingWheel::reset() { sim::travel = 0; }
} // namespace lemlib

using namespace lemlib;

static int mm(double inches) { return std::lround(25.4 * inches); }

static bool near(float a, float b) { return std::abs(a - b) < 0.025; }

static void step(unsigned ms = 50) {
    sim::now += ms;
    update();
}

int main() {
    pros::Imu imu;
    TrackingWheel left((pros::MotorGroup*)nullptr, 3, -6, 300), right((pros::MotorGroup*)nullptr, 3, 6, 300);
    setSensors({&left, &right, nullptr, nullptr, &imu}, {nullptr, nullptr, 12, 3, 300, 0});
    step();
    assert(!getWallStats().enabled && !sim::reads);

    WallConfig cfg;
    assert(!enableWallLocalization(cfg));
    cfg.sensors[0] = {1, 0, 6, 0};
    assert(enableWallLocalization(cfg));
    auto bad = cfg;
    bad.sensors[1] = bad.sensors[0];
    assert(!enableWallLocalization(bad));
    bad.sensors[1].port = 22;
    assert(!enableWallLocalization(bad));
    bad = cfg;
    bad.maxAngleDeg = NAN;
    assert(!enableWallLocalization(bad));
    assert(getWallStats().enabled);

    // Straight-on measurement: prior variance 4, range variance 1, gain magnitude 0.8.
    setPose({0, 2, 0});
    sim::ranges[1] = mm(66);
    step();
    assert(near(getPose().y, 0.4) && getSpeed().y == 0 && getPose().x == 0);
    step(10);
    assert(sim::reads == 1);
    step(40);
    assert(getPose().y < 0.3 && getWallStats().accepted[0] == 2);
    setPose({0, 2, 0});
    step();
    assert(near(getPose().y, 0.4)); // covariance also reset
    disableWallLocalization();
    const auto before = getPose();
    step();
    assert(sim::reads == 3 && getPose().y == before.y);

    cfg.mode = WallMode::Reset;
    cfg.sensors[0] = {1, 3, 5, 0};
    assert(enableWallLocalization(cfg));
    setPose({8, 33, 20});
    const double a = 20 * M_PI / 180;
    sim::ranges[1] = mm((72 - 30 + 3 * std::sin(a)) / std::cos(a) - 5);
    step();
    assert(near(getPose().y, 30) && getPose().x == 8 && near(getPose().theta, 20));

    // Four faces with distinct offsets, translated origin, both negative normals last.
    cfg.minX = cfg.minY = 0;
    cfg.maxX = cfg.maxY = 144;
    cfg.sensors = {{{1, 0, 6, 0}, {2, 5, 0, 90}, {3, 0, -4, 180}, {4, -3, 0, -90}}};
    assert(enableWallLocalization(cfg));
    setPose({70, 75, 0});
    sim::ranges[1] = mm(64);
    sim::ranges[2] = mm(66);
    sim::ranges[3] = mm(70);
    sim::ranges[4] = mm(70);
    step();
    for (auto n : getWallStats().accepted) assert(n == 1);
    assert(near(getPose().x, 73) && near(getPose().y, 74));

    cfg = {};
    cfg.sensors[0] = {1};
    assert(enableWallLocalization(cfg));
    setPose({0, 42, 0});
    for (int value : {0, -1, INT32_MAX, 9999, 2001, mm(10)}) {
        sim::ranges[1] = value;
        step();
    }
    sim::ranges[1] = mm(30);
    for (int quality : {0, INT32_MAX}) {
        sim::confidence = quality;
        step();
    }
    sim::confidence = 63;
    setPose({0, 42, 44});
    step();
    setPose({71, 42, 0});
    step();
    assert(getWallStats().rejected[0] == 10 && !getWallStats().accepted[0]);
    setPose({0, 66, 0});
    sim::confidence = 0;
    sim::ranges[1] = mm(6);
    step();
    assert(getWallStats().accepted[0] == 1);
    sim::confidence = 63;

    cfg.initialPositionSigma = 0.2f;
    assert(enableWallLocalization(cfg));
    setPose({0, 42, 0});
    sim::ranges[1] = mm(26); // under hard gate, over 3 sigma
    step();
    assert(getPose().y == 42 && getWallStats().rejected[0] == 1);

    // Heading Jacobian for a front beam mounted right of center.
    cfg = {};
    cfg.sensors[0] = {1, 6, 0, 0};
    assert(enableWallLocalization(cfg));
    setPose({0, 42, 360});
    sim::ranges[1] = mm(31);
    step();
    assert(getPose().theta > 360 && getPose().y < 42);
    imu.rotation = 10;
    step(10);
    assert(near(getPose().theta, 370.08f));

    // Simulate a 50-inch approach with 6% excess encoder travel and interrupted ranging.
    cfg.sensors[0] = {1, 0, 5, 0, 0.5f};
    assert(enableWallLocalization(cfg));
    setPose({0, 0, 0});
    sim::now = UINT32_MAX - 20;
    for (int i = 1; i <= 200; ++i) {
        sim::travel = i * 0.265f;
        sim::ranges[1] = i > 50 && i < 100 ? 9999 : mm(67 - i * 0.25);
        step(10);
    }
    const float error = std::abs(getPose().y - 50);
    assert(error < 1 && getWallStats().rejected[0] > 0 && getWallStats().accepted[0] > 25);
    printf("Distance checks: simulated 50 in approach, raw error 3 in, filtered %.3f in\n", error);

    disableWallLocalization();
    assert(!startRelocalization() && !applyRelocalization());
    cfg = {};
    cfg.sensors[0] = {1, 0, 5, 0};
    cfg.sensors[1] = {2, 5, 0, 90};
    assert(enableWallLocalization(cfg));
    setPose({9, 8, 0});
    const auto baseline = getOdomTravel();
    assert(!setWallSensorMask(16));
    assert(setWallSensorMask(0));
    const auto oldReads = sim::reads;
    step();
    assert(sim::reads == oldReads && getWallStats().sigmaX >= 2);
    assert(setWallSensorMask(1));
    sim::ranges[1] = mm(67);
    sim::ranges[2] = mm(67);
    assert(!startRelocalization(NAN) && startRelocalization(12));
    for (int i = 0; i < 10; ++i) step();
    assert(!getRelocalization().ready && !applyRelocalization());
    assert(setWallSensorMask(3) && !getRelocalization().active);
    assert(startRelocalization(12));
    for (int i = 0; i < 14; ++i) step();
    const auto estimate = getRelocalization();
    printf("MCL estimate %.2f, %.2f spread %.2f\n", estimate.x, estimate.y, estimate.spread);
    assert(estimate.ready && std::hypot(estimate.x, estimate.y) < 1.5);
    assert(getPose().x == 9 && getPose().y == 8);
    sim::now += 300;
    assert(!applyRelocalization());
    step();
    assert(applyRelocalization() && !getRelocalization().active);
    assert(std::hypot(getPose().x, getPose().y) < 1.5 && getOdomTravel().inches == baseline.inches);
    step();
    assert(getWallStats().sigmaX < 2 && getWallStats().sigmaY < 2);
    assert(startRelocalization());
    sim::travel += 1;
    step();
    assert(!getRelocalization().active);
    assert(startRelocalization());
    cancelRelocalization();
    assert(!getRelocalization().active);
    disableWallLocalization();
    assert(getWallStats().sigmaX == -1);

    AutoGrab grab(60, 100, 2);
    assert(!grab.update(55) && !grab.update(9999) && !grab.update(55) && grab.update(54));
    assert(!grab.update(50) && !grab.update(85) && !grab.update(110) && !grab.update(110));
    assert(!grab.update(55) && grab.update(55));
    const LiftCalibration lift {500, 100, 16};
    assert(lift.height(300) == 8 && !lift.height(99) && !lift.height(9999) && !lift.height(INT32_MAX));
    puts("PASS wall localization, EKF, grab and lift");
}
