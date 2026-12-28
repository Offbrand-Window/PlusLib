#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace lemlib {
enum class WallMode { ExtendedKalman, Reset };

/** One beam. Offsets in inches from the odometry center, yaw clockwise from forward. */
struct WallSensor {
        std::uint8_t port = 0; // 0 skips this slot
        float right = 0;
        float forward = 0;
        float yawDeg = 0;
        float sigma = 1; // range standard deviation in inches
};

/** Rectangular inside wall coordinates and tuning. Measure these on your field. */
struct WallConfig {
        std::array<WallSensor, 4> sensors {};
        float minX = -72, maxX = 72, minY = -72, maxY = 72;
        WallMode mode = WallMode::ExtendedKalman;
        std::uint32_t periodMs = 50;
        int minMm = 30, maxMm = 2000;
        int minConfidence = 10; // checked only above 200 mm
        float maxAngleDeg = 30; // away from wall normal
        float maxError = 6; // maximum perpendicular error in inches
        float cornerMargin = 3; // ignore hits this close to a corner, inches
        float initialPositionSigma = 2; // inches
        float initialHeadingSigmaDeg = 2;
        float positionNoise = 0.12f; // inches per sqrt(inch traveled)
        float turnNoiseDeg = 0.08f; // degrees per sqrt(degree turned)
};

struct WallStats {
        bool enabled = false;
        std::array<std::uint32_t, 4> accepted {}, rejected {};
};

/** Copy settings into shared odometry. Invalid settings return false and leave prior settings intact. */
[[nodiscard]] bool enableWallLocalization(const WallConfig& config);
/** Stop ranging and continue normal odometry at the current pose. */
void disableWallLocalization();
/** Cumulative per-slot counts since the last successful enable. */
WallStats getWallStats();

/** Convert a raw V5 reading to inches. Ignore errors, missing targets and out-of-range readings. */
inline std::optional<float> distanceInches(std::int32_t mm) {
    if (mm < 20 || mm > 2000) return std::nullopt;
    return mm / 25.4f;
}

} // namespace lemlib
