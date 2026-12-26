// Field-wise overlays for coordinate and pose paths. Validate before normalizing.
#pragma once
#include "lemlib/chassis/chassis.hpp"
#include <algorithm>
#include <cmath>

namespace pluslib_detail {
inline lemlib::MoveToPathParams resolveWaypoint(const lemlib::MoveToPathParams& base,
                                                const lemlib::PathParamsOverride& o, bool heading_lock = false) {
    return {o.forwards.value_or(base.forwards),   o.maxSpeed.value_or(base.maxSpeed),
            o.minSpeed.value_or(base.minSpeed),   o.earlyExitRange.value_or(base.earlyExitRange),
            o.lookahead.value_or(base.lookahead), o.headingLock.value_or(base.headingLock || heading_lock)};
}

inline bool validWaypointParams(const lemlib::MoveToPathParams& p) {
    return std::isfinite(p.maxSpeed) && p.maxSpeed > 0 && std::isfinite(p.minSpeed) &&
           std::isfinite(p.earlyExitRange) && std::isfinite(p.lookahead) && p.lookahead > 0;
}

inline lemlib::MoveToPathParams normalizeWaypointParams(lemlib::MoveToPathParams p) {
    p.maxSpeed = std::min(p.maxSpeed, 127.f);
    p.minSpeed = std::min(std::fabs(p.minSpeed), p.maxSpeed);
    p.earlyExitRange = std::fabs(p.earlyExitRange);
    return p;
}

inline bool sameWaypointParams(const lemlib::MoveToPathParams& a, const lemlib::MoveToPathParams& b) {
    return a.forwards == b.forwards && a.maxSpeed == b.maxSpeed && a.minSpeed == b.minSpeed &&
           a.earlyExitRange == b.earlyExitRange && a.lookahead == b.lookahead && a.headingLock == b.headingLock;
}
} // namespace pluslib_detail
