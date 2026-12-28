#pragma once

#include <cstdint>
#include <cstdio>
#include <vector>
#include "lemlib/pose.hpp"

namespace lemlib {
// All distances in inches, time in seconds. Path headings are clockwise degrees from +Y.
struct ProfileLimits {
        float speed = 32, acceleration = 42, braking = 48, lateralAcceleration = 34;
        float wheelSpeed = 48;
        bool reverse = false;
};

struct TrajectorySample {
        float time, x, y, heading, velocity, omega; // signed in/s, clockwise rad/s
};

class Trajectory {
    public:
        // Includes the starting pose. Invalid, degenerate or oversized routes return an empty profile.
        static Trajectory plan(const std::vector<Pose>& knots, float trackWidth, ProfileLimits limits = {});
        TrajectorySample sample(float seconds) const;

        float duration() const { return points.empty() ? 0 : points.back().time; }

        const std::vector<TrajectorySample>& samples() const { return points; }

        float width() const { return track; }

        float wheelLimit() const { return wheel; }
    private:
        std::vector<TrajectorySample> points;
        float track = 0, wheel = 0;
};

// Output in PROS command units (127 full scale), wheel speed in in/s and acceleration in in/s².
struct WheelGains {
        float kS = 0, kV = 127.f / 52.f, kA = 0, kP = 0.15f;
};

struct RamseteConfig {
        WheelGains left {}, right {};
        float b = 2, zeta = 0.7f; // b uses metres internally
        float maxCommand = 100, positionTolerance = 1, headingTolerance = 3;
        std::uint32_t settleMs = 100;
};

enum class MotionResult {
    Idle,
    Running,
    Finished,
    Reached,
    TimedOut,
    Stalled,
    Canceled,
    ModeChanged,
    Invalid,
    MissedPose
};

// A zero window disables stall monitoring. Retry pauses in place and resumes at most once.
struct StallPolicy {
        std::uint32_t windowMs = 0;
        float minCommand = 38, minTravel = 0.35f, minTurnDeg = 3;
        std::uint32_t retryPauseMs = 0;
};

// Monotonic travel and signed body increments, independent of field-pose corrections.
struct OdomTravel {
        double inches = 0, forward = 0, turnDeg = 0;
};

OdomTravel getOdomTravel();

struct TelemetryFrame {
        std::uint32_t ms, motion;
        float x, y, heading, forward, turn, left, right;
        float refX, refY, refHeading;
        float sigmaX, sigmaY, sigmaHeading;
        MotionResult result;
        unsigned retries;
        std::uint8_t activeSensors;
};

// Drain outside the control loop. Oldest frames are overwritten when the queue fills.
void enableTelemetry(bool enabled = true);
bool readTelemetry(TelemetryFrame& frame);
std::uint32_t droppedTelemetry();
unsigned writeTelemetry(std::FILE* stream, unsigned limit = 64, bool header = false);
} // namespace lemlib
