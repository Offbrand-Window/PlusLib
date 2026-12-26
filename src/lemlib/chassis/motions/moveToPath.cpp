#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"
#include "coordinatePathGeometry.hpp"
#include "waypointParams.hpp"

namespace {
constexpr unsigned maxPoints = 4096;
constexpr float pi = 3.14159265358979323846f;

bool validPoints(const std::vector<lemlib::PathPoint>& points, const lemlib::MoveToPathParams& params) {
    return !points.empty() && points.size() <= maxPoints &&
           std::all_of(points.begin(), points.end(), [&](const auto& p) {
               return pluslib_detail::finite({p.x, p.y}) &&
                      pluslib_detail::validWaypointParams(pluslib_detail::resolveWaypoint(params, p.params));
           });
}
} // namespace

bool lemlib::Chassis::runCoordinatePursuit(const std::vector<PathPoint>& points, int timeout, MoveToPathParams params,
                                           uint8_t compState, std::size_t terminalLegFirst) {
    using namespace pluslib_detail;
    const auto start = pros::millis();
    auto stop = [&]() {
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    };
    if (timeout <= 0 || !validWaypointParams(params) || !validPoints(points, params) ||
        !std::isfinite(drivetrain.trackWidth) || drivetrain.trackWidth <= 0) {
        stop();
        return false;
    }
    const Pose initial = getPose(true);
    Route route;
    route.nodes.reserve(points.size() + 1);
    if (!std::isfinite(initial.theta) || !route.append({initial.x, initial.y})) {
        stop();
        return false;
    }
    // Each geometric segment maps to its destination, not the lookahead carrot.
    // Coincident coordinates create no segment and cannot shift later overrides.
    std::vector<std::uint16_t> destinations;
    destinations.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto oldSize = route.nodes.size();
        if (!route.append({points[i].x, points[i].y})) {
            stop();
            return false;
        }
        if (route.nodes.size() != oldSize) destinations.push_back(static_cast<std::uint16_t>(i));
    }
    if (destinations.empty()) {
        stop();
        return true;
    }
    auto settingsAt = [&](std::size_t segment) {
        return normalizeWaypointParams(resolveWaypoint(params, points[destinations[segment]].params));
    };
    const auto terminal = settingsAt(destinations.size() - 1);
    const bool small = lateralSettings.smallError > 0 && lateralSettings.smallErrorTimeout > 0;
    const bool large = lateralSettings.largeError > 0 && lateralSettings.largeErrorTimeout > 0;
    const float hold = small && large ? std::min(lateralSettings.smallError, lateralSettings.largeError)
                       : small        ? lateralSettings.smallError
                       : large        ? lateralSettings.largeError
                                      : 0.25f;
    lateralSmallExit.reset();
    lateralLargeExit.reset();
    // Latch total planned travel for a motion-setpoint schedule (inches).
    // The route includes the actual starting pose, not just input knots.
    // Error-magnitude schedules still select gains from each remaining error.
    lateralPID.reset(route.length());
    angularPID.reset();
    XY last {initial.x, initial.y};
    float lastV = 0, lastTurn = 0;
    bool aligned = true, success = false;
    while (motionRunning && pros::competition::get_status() == compState &&
           pros::millis() - start < static_cast<uint32_t>(timeout)) {
        const auto pose = getPose(true);
        const XY pos {pose.x, pose.y};
        if (!finite(pos) || !std::isfinite(pose.theta)) break;
        distTraveled += distance(pos, last);
        last = pos;
        route.advanceWithLookahead(pos, [&](std::size_t segment) {
            return points[destinations[segment]].params.lookahead.value_or(params.lookahead);
        });
        const auto leg = settingsAt(route.segment);
        const float maxV = leg.maxSpeed, minV = leg.minSpeed;
        const float endpointError = distance(pos, route.nodes.back().p);
        const float remaining = std::max(route.length() - route.s, endpointError);
        const bool smallDone = small && lateralSmallExit.update(remaining);
        const bool largeDone = large && lateralLargeExit.update(remaining);
        if (smallDone || largeDone || (!small && !large && remaining <= hold) ||
            (destinations[route.segment] >= terminalLegFirst && terminal.minSpeed > 0 &&
             remaining <= terminal.earlyExitRange)) {
            success = true;
            break;
        }
        if (remaining <= hold) {
            stop();
            lastV = lastTurn = 0;
            pros::delay(10);
            continue;
        }
        const XY target = route.carrot(leg.lookahead);
        const float heading = pose.theta + (leg.forwards ? 0.f : pi);
        const float error = std::remainder(std::atan2(target.x - pos.x, target.y - pos.y) - heading, 2 * pi);
        // Classic pure pursuit is singular for a carrot directly behind the chassis.
        // Realign before translating, with hysteresis to avoid hunting at the boundary.
        if (aligned && std::fabs(error) > 1.48f) {
            aligned = false;
            // This pivot is a separate angular control phase; use its initial
            // turn magnitude (degrees) for a motion-setpoint schedule.
            angularPID.reset(radToDeg(error));
            lastTurn = 0;
        }
        if (!aligned && std::fabs(error) < 0.78f) {
            aligned = true;
            // Clear accumulated PID state after stopping for alignment, but
            // keep the same lateral motion-setpoint anchor through this route.
            lateralPID.reset(route.length());
            lastV = 0;
        }
        float left = 0, right = 0;
        if (!aligned) {
            float turn = std::clamp(angularPID.update(radToDeg(error)), -maxV, maxV);
            turn = slew(turn, lastTurn, std::fabs(angularSettings.slew));
            lastTurn = turn;
            left = turn;
            right = -turn;
        } else {
            float v = std::clamp(lateralPID.update(remaining), 0.f, maxV);
            if (v > 0) v = std::max(v, minV);
            // Limit acceleration, not braking near path end.
            if (v > lastV) v = slew(v, lastV, std::fabs(lateralSettings.slew));
            lastV = v;
            const float bend = pluslib_detail::curvature(pos, heading, target) * drivetrain.trackWidth * 0.5f;
            const float linear = leg.forwards ? v : -v;
            left = linear + v * bend;
            right = linear - v * bend;
        }
        if (!std::isfinite(left) || !std::isfinite(right)) break;
        const float scale = std::max(1.f, std::max(std::fabs(left), std::fabs(right)) / maxV);
        if (!motionRunning || pros::competition::get_status() != compState) break;
        drivetrain.leftMotors->move(left / scale);
        drivetrain.rightMotors->move(right / scale);
        pros::delay(10);
    }
    stop();
    return success;
}

void lemlib::Chassis::moveToPath(std::vector<PathPoint> points, int timeout, MoveToPathParams params, bool async,
                                 bool heading_lock) {
    using namespace pluslib_detail;
    if (timeout <= 0 || !validWaypointParams(params) || !validPoints(points, params)) return;
    // A repeated coordinate has no incoming travel. Ignore its settings after
    // validating them, including at a mode boundary or at the end of the route.
    std::size_t kept = 1;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const float d = distance({points[kept - 1].x, points[kept - 1].y}, {points[i].x, points[i].y});
        if (!std::isfinite(d)) return;
        if (d <= 1e-4f) continue;
        if (kept != i) points[kept] = points[i];
        ++kept;
    }
    points.resize(kept);
    params.headingLock = params.headingLock || heading_lock;
    dispatchMotion(async, [this, points = std::move(points), timeout, params]() {
        const auto start = pros::millis();
        const auto compState = motionCompState;
        const auto remaining = [&]() {
            const auto elapsed = pros::millis() - start;
            return !motionRunning || pros::competition::get_status() != compState ||
                           elapsed >= static_cast<uint32_t>(timeout)
                       ? 0
                       : timeout - static_cast<int>(elapsed);
        };
        const auto at = [&](std::size_t i) {
            return normalizeWaypointParams(resolveWaypoint(params, points[i].params));
        };
        const auto explicitExit = [&](std::size_t i, const MoveToPathParams& leg) {
            return points[i].params.earlyExitRange.has_value() && leg.minSpeed > 0 && leg.earlyExitRange > 0;
        };
        for (std::size_t i = 0; i < points.size();) {
            const auto leg = at(i);
            if (!remaining()) return;
            if (leg.headingLock) {
                const auto& target = points[i];
                const auto pose = getPose();
                if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) return;
                const float dx = target.x - pose.x, dy = target.y - pose.y;
                const float length = std::hypot(dx, dy);
                if (!std::isfinite(length)) return;
                if (length > 1e-4f) {
                    const bool end = i + 1 == points.size() || explicitExit(i, leg);
                    const MoveToPointParams straight {leg.forwards, leg.maxSpeed,
                                                      (end || target.params.minSpeed.has_value()) ? leg.minSpeed : 0.f,
                                                      end ? leg.earlyExitRange : 0.f};
                    const float heading = radToDeg(std::atan2(dx, dy)) + (leg.forwards ? 0.f : 180.f);
                    if (!runStraightSegment(target.x, target.y, heading, remaining(), straight, compState)) return;
                }
                ++i;
                continue;
            }

            // Speeds and lookaheads can change without stopping or resetting a PID.
            // Only split for a direction/lock transition or a requested early-exit boundary.
            std::size_t end = i + 1;
            while (end < points.size()) {
                const auto next = at(end);
                if (next.headingLock || next.forwards != leg.forwards || explicitExit(end - 1, at(end - 1))) break;
                ++end;
            }
            // A waypoint-specific exit range belongs to its approach leg. Even an
            // intentionally huge range must not finish the run from an earlier leg.
            const auto& terminalOptions = points[end - 1].params;
            const std::size_t armAt = (terminalOptions.minSpeed || terminalOptions.earlyExitRange) ? end - 1 - i : 0;
            if (i == 0 && end == points.size()) {
                runCoordinatePursuit(points, remaining(), params, compState, armAt);
                return;
            }
            std::vector<PathPoint> run(points.begin() + i, points.begin() + end);
            if (end < points.size() && !explicitExit(end - 1, at(end - 1))) {
                // Don't cut a direction/lock transition short using the whole path's exit range.
                run.back().params.earlyExitRange = 0.f;
                if (!run.back().params.minSpeed) run.back().params.minSpeed = 0.f;
            }
            if (!runCoordinatePursuit(run, remaining(), params, compState, armAt)) return;
            i = end;
        }
    });
}
