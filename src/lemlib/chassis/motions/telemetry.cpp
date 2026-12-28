#include "lemlib/chassis/chassis.hpp"
#include "lemlib/distance.hpp"
#include <mutex>

namespace lemlib {
namespace {
std::atomic<bool> enabled {false};
pros::Mutex bufferLock;
constexpr unsigned capacity = 256;
std::array<TelemetryFrame, capacity> frames {};
unsigned head = 0, count = 0;
std::uint32_t dropped = 0;
} // namespace

void enableTelemetry(bool on) {
    std::lock_guard guard(bufferLock);
    if (on) head = count = dropped = 0;
    enabled = on;
}

void Chassis::record(float left, float right, MotionResult result) {
    if (!enabled.load()) return;
    const Pose p = getPose();
    const auto travel = getOdomTravel();
    const auto stats = getWallStats();
    const auto target = reference.value_or(TrajectorySample {0, NAN, NAN, NAN, 0, 0});
    TelemetryFrame f {pros::millis(),
                      motionId,
                      p.x,
                      p.y,
                      p.theta,
                      static_cast<float>(travel.forward),
                      static_cast<float>(travel.turnDeg),
                      left,
                      right,
                      target.x,
                      target.y,
                      target.heading,
                      stats.sigmaX,
                      stats.sigmaY,
                      stats.sigmaHeading,
                      result,
                      retries,
                      static_cast<std::uint8_t>(stats.enabled ? stats.activeMask : 0)};
    std::lock_guard guard(bufferLock);
    if (!enabled.load()) return;
    if (count == capacity) {
        head = (head + 1) % capacity;
        --count;
        ++dropped;
    }
    frames[(head + count++) % capacity] = f;
}

std::uint32_t droppedTelemetry() {
    std::lock_guard guard(bufferLock);
    return dropped;
}

bool readTelemetry(TelemetryFrame& frame) {
    std::lock_guard guard(bufferLock);
    if (!count) return false;
    frame = frames[head];
    head = (head + 1) % capacity;
    --count;
    return true;
}

unsigned writeTelemetry(std::FILE* stream, unsigned limit, bool header) {
    if (!stream) return 0;
    if (header)
        std::fprintf(stream, "ms,motion,x,y,heading,forward,turn,left,right,refX,refY,refHeading,sigmaX,sigmaY,"
                             "sigmaHeading,result,retries,mask\n");
    unsigned n = 0;
    TelemetryFrame f {};
    while (n < limit && readTelemetry(f)) {
        if (std::fprintf(stream, "%lu,%lu,%.4f,%.4f,%.3f,%.5f,%.4f,%.2f,%.2f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%u,%u,%u\n",
                         static_cast<unsigned long>(f.ms), static_cast<unsigned long>(f.motion), f.x, f.y, f.heading,
                         f.forward, f.turn, f.left, f.right, f.refX, f.refY, f.refHeading, f.sigmaX, f.sigmaY,
                         f.sigmaHeading, static_cast<unsigned>(f.result), f.retries,
                         static_cast<unsigned>(f.activeSensors)) < 0)
            break;
        ++n;
    }
    return n;
}
} // namespace lemlib
