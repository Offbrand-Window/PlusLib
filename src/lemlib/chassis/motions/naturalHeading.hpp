// Geometry only. Field inches; body bearings in clockwise degrees from +Y.
#pragma once
#include <cmath>

namespace pluslib_detail {
inline constexpr double naturalCoincident = 1e-4;
inline constexpr double naturalRadiansPerDegree = 0.017453292519943295769;

// For a single target there is no next waypoint. Use the incoming line, or keep
// the measured body heading when there is no translation to define a bearing.
inline float naturalApproachHeading(float fromX, float fromY, float toX, float toY, bool forwards,
                                    float fallbackDegrees) {
    const double dx = static_cast<double>(toX) - fromX, dy = static_cast<double>(toY) - fromY;
    if (std::hypot(dx, dy) <= naturalCoincident) return fallbackDegrees;
    return static_cast<float>(
        std::remainder(std::atan2(dx, dy) / naturalRadiansPerDegree + (forwards ? 0.0 : 180.0), 360.0));
}
} // namespace pluslib_detail
