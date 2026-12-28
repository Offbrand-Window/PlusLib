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

/** Stationary Monte Carlo position estimate with known heading. Spread is radial RMS in inches. */
struct Relocalization {
        bool active = false, ready = false;
        float x = 0, y = 0, spread = -1;
        std::uint32_t sampleMs = 0;
};

[[nodiscard]] bool startRelocalization(float radiusInches = 12);
Relocalization getRelocalization();
[[nodiscard]] bool applyRelocalization();
void cancelRelocalization();

struct WallStats {
        bool enabled = false;
        std::uint8_t activeMask = 15;
        // EKF marginal standard deviations in inches, inches, degrees. Negative if unavailable.
        float sigmaX = -1, sigmaY = -1, sigmaHeading = -1;
        std::array<std::uint32_t, 4> accepted {}, rejected {};
};

/** Copy settings into shared odometry. Invalid settings return false and leave prior settings intact. */
[[nodiscard]] bool enableWallLocalization(const WallConfig& config);
/** Bits 0..3 select configured slots without clearing the filter. Zero suspends corrections. */
[[nodiscard]] bool setWallSensorMask(std::uint8_t mask);
/** Stop ranging and continue normal odometry at the current pose. */
void disableWallLocalization();
/** Cumulative per-slot counts since the last successful enable. */
WallStats getWallStats();

/** Convert a raw V5 reading to inches. Ignore errors, missing targets and out-of-range readings. */
inline std::optional<float> distanceInches(std::int32_t mm) {
    if (mm < 20 || mm > 2000) return std::nullopt;
    return mm / 25.4f;
}

/** One grab request per approach. Call once per fresh sample, and only while pickup is armed. */
class AutoGrab {
    public:
        AutoGrab(int nearMm, int clearMm, unsigned samples = 3)
            : nearMm(nearMm),
              clearMm(clearMm),
              samples(samples) {}

        bool update(std::int32_t mm) {
            if (!distanceInches(mm) || nearMm < 20 || clearMm <= nearMm || clearMm > 2000 || !samples) {
                count = 0;
                return false;
            }
            if (latched ? mm < clearMm : mm > nearMm) {
                count = 0;
                return false;
            }
            if (++count < samples) return false;
            count = 0;
            latched = !latched;
            return latched;
        }

        void reset() {
            count = 0;
            latched = false;
        }
    private:
        int nearMm, clearMm;
        unsigned samples, count = 0;
        bool latched = false;
};

/** Two measured endpoints for a linear lift. The range may decrease as the lift rises. */
struct LiftCalibration {
        int bottomMm, topMm;
        float travelInches;

        std::optional<float> height(std::int32_t mm) const {
            if (!distanceInches(mm) || !distanceInches(bottomMm) || !distanceInches(topMm) || bottomMm == topMm ||
                !std::isfinite(travelInches) || travelInches <= 0)
                return std::nullopt;
            const float fraction = static_cast<float>(mm - bottomMm) / (topMm - bottomMm);
            if (fraction < 0 || fraction > 1) return std::nullopt;
            return fraction * travelInches;
        }
};
} // namespace lemlib
