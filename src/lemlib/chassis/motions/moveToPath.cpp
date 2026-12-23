#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"
#include "coordinatePathGeometry.hpp"

namespace {
constexpr unsigned maxPoints = 4096;
constexpr float pi = 3.14159265358979323846f;

bool validParams(const lemlib::MoveToPathParams& p) {
    return std::isfinite(p.maxSpeed) && p.maxSpeed > 0 && std::isfinite(p.minSpeed) &&
           std::isfinite(p.earlyExitRange) && std::isfinite(p.lookahead) && p.lookahead > 0;
}

bool validPoints(const std::vector<lemlib::PathPoint>& points) {
    return !points.empty() && points.size() <= maxPoints && std::all_of(points.begin(), points.end(), [](auto p) {
        return pluslib_detail::finite({p.x, p.y});
    });
}
} // namespace

bool lemlib::Chassis::runCoordinatePursuit(const std::vector<PathPoint>& points, int timeout, MoveToPathParams params,
                                           uint8_t compState) {
    using namespace pluslib_detail;
    const auto start = pros::millis();
    auto stop = [&]() {
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    };
    if (timeout <= 0 || !validParams(params) || !validPoints(points) || !std::isfinite(drivetrain.trackWidth) ||
        drivetrain.trackWidth <= 0) {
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
    for (auto p : points)
        if (!route.append({p.x, p.y})) {
            stop();
            return false;
        }
    if (route.nodes.size() < 2) {
        stop();
        return true;
    }
    const float maxV = std::min(params.maxSpeed, 127.f);
    const float minV = std::min(std::fabs(params.minSpeed), maxV);
    const float early = std::fabs(params.earlyExitRange);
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
        route.advance(pos, params.lookahead);
        const float endpointError = distance(pos, route.nodes.back().p);
        const float remaining = std::max(route.length() - route.s, endpointError);
        const bool smallDone = small && lateralSmallExit.update(remaining);
        const bool largeDone = large && lateralLargeExit.update(remaining);
        if (smallDone || largeDone || (!small && !large && remaining <= hold) || (minV > 0 && remaining <= early)) {
            success = true;
            break;
        }
        if (remaining <= hold) {
            stop();
            lastV = lastTurn = 0;
            pros::delay(10);
            continue;
        }
        const XY target = route.carrot(params.lookahead);
        const float heading = pose.theta + (params.forwards ? 0.f : pi);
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
            const float linear = params.forwards ? v : -v;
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
    dispatchMotion(async, [this, points = std::move(points), timeout, params, heading_lock]() {
        if (timeout <= 0 || !validParams(params) || !validPoints(points)) return;
        const auto start = pros::millis();
        const auto compState = motionCompState;
        if (!(heading_lock || params.headingLock)) {
            runCoordinatePursuit(points, timeout, params, compState);
            return;
        }
        for (std::size_t i = 0; i < points.size(); ++i) {
            const auto elapsed = pros::millis() - start;
            if (!motionRunning || pros::competition::get_status() != compState ||
                elapsed >= static_cast<uint32_t>(timeout))
                break;
            const auto pose = getPose();
            const auto p = points[i];
            const float dx = p.x - pose.x, dy = p.y - pose.y;
            if (std::hypot(dx, dy) <= 1e-4f) continue;
            const bool final = i + 1 == points.size();
            MoveToPointParams leg {params.forwards, params.maxSpeed, final ? params.minSpeed : 0.f,
                                   final ? params.earlyExitRange : 0.f};
            const float heading = radToDeg(std::atan2(dx, dy)) + (params.forwards ? 0.f : 180.f);
            if (!runStraightSegment(p.x, p.y, heading, timeout - static_cast<int>(elapsed), leg, compState)) break;
        }
    });
}
