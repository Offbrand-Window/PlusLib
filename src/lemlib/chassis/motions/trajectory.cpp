#include <array>
#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>

namespace lemlib {
namespace {
constexpr float rad = 0.01745329252f;

bool positive(float x) { return std::isfinite(x) && x > 0; }

bool valid(WheelGains g) {
    return positive(g.kV) && std::isfinite(g.kS) && g.kS >= 0 && g.kS < 127 && std::isfinite(g.kA) && g.kA >= 0 &&
           std::isfinite(g.kP) && g.kP >= 0;
}

float effort(WheelGains g, float v, float acceleration, float measured) {
    const float friction = std::abs(v) < 0.01f ? 0 : std::copysign(g.kS, v);
    return friction + g.kV * v + g.kA * acceleration + g.kP * (v - measured);
}

float separation(const TrajectorySample& a, const TrajectorySample& b) { return std::hypot(a.x - b.x, a.y - b.y); }
} // namespace

Trajectory Trajectory::plan(const std::vector<Pose>& knots, float trackWidth, ProfileLimits limits) {
    if (knots.size() < 2 || knots.size() > 256 || !positive(trackWidth) || !positive(limits.acceleration) ||
        !positive(limits.braking) || !positive(limits.speed) || !positive(limits.wheelSpeed) ||
        !positive(limits.lateralAcceleration))
        return {};
    Trajectory result;
    result.track = trackWidth;
    result.wheel = limits.wheelSpeed;
    auto& nodes = result.points;
    const float direction = limits.reverse ? -1 : 1;
    // Cubic Hermite with analytic tangents. Store unsigned speeds and curvature until timing is known.
    for (size_t j = 1; j < knots.size(); ++j) {
        const auto& a = knots[j - 1];
        const auto& b = knots[j];
        const float dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
        if (!(length >= 0.01f && length <= 2048) || !std::isfinite(a.theta) || !std::isfinite(b.theta)) return {};
        const float h0 = std::remainder(a.theta, 360.f) * rad, h1 = std::remainder(b.theta, 360.f) * rad;
        const float ax = direction * length * std::sin(h0), ay = direction * length * std::cos(h0);
        const float bx = direction * length * std::sin(h1), by = direction * length * std::cos(h1);
        const int n = std::max(8, int(std::ceil(length * 3)));
        if (nodes.size() + n + 1 > 4096) return {};
        for (int i = 0; i <= n; ++i) {
            const float u = float(i) / n;
            auto axis = [&](float delta, float m0, float m1) {
                const float p = m0 + m1 - 2 * delta, q = 3 * delta - 2 * m0 - m1;
                return std::array<float, 3> {((p * u + q) * u + m0) * u, (3 * p * u + 2 * q) * u + m0,
                                             6 * p * u + 2 * q};
            };
            const auto X = axis(dx, ax, bx), Y = axis(dy, ay, by);
            const float rate = std::hypot(X[1], Y[1]);
            if (rate < 0.01f * length) return {}; // cusp
            const float curvature = (Y[1] * X[2] - X[1] * Y[2]) / (rate * rate * rate);
            const float bend = std::abs(curvature);
            const float cap = std::min({limits.speed, limits.wheelSpeed / (1 + bend * trackWidth / 2),
                                        std::sqrt(limits.lateralAcceleration / std::max(1e-8f, bend))});
            if (!positive(cap)) return {};
            if (i == 0 && !nodes.empty()) {
                nodes.back().velocity = std::min(nodes.back().velocity, cap);
                nodes.back().omega = (nodes.back().omega + curvature) / 2;
                continue;
            }
            float heading = std::atan2(direction * X[1], direction * Y[1]) / rad;
            if (!nodes.empty()) {
                const float change = std::remainder(heading - nodes.back().heading, 360.f);
                if (std::abs(change) > 45) return {};
                heading = nodes.back().heading + change;
            }
            nodes.push_back({0, i == n ? b.x : a.x + X[0], i == n ? b.y : a.y + Y[0], heading, cap, curvature});
        }
    }
    nodes.front().velocity = nodes.back().velocity = 0;
    auto limit = [](TrajectorySample& to, const TrajectorySample& from, float accel) {
        to.velocity =
            std::min(to.velocity, std::sqrt(from.velocity * from.velocity + 2 * accel * separation(to, from)));
    };
    for (size_t i = 1; i < nodes.size(); ++i) limit(nodes[i], nodes[i - 1], limits.acceleration);
    for (size_t i = nodes.size() - 1; i > 0; --i) limit(nodes[i - 1], nodes[i], limits.braking);
    for (size_t i = 0; i < nodes.size(); ++i) {
        auto& node = nodes[i];
        if (i) {
            const auto& prev = nodes[i - 1];
            node.time = prev.time + 2 * separation(node, prev) / (node.velocity + std::abs(prev.velocity));
            if (!std::isfinite(node.time) || node.time <= prev.time) return {};
        }
        node.omega *= node.velocity;
        node.velocity *= direction;
    }
    return result;
}

TrajectorySample Trajectory::sample(float t) const {
    if (points.empty() || !std::isfinite(t)) return {};
    if (t <= 0) return points.front();
    if (t >= duration()) return points.back();
    const auto hi =
        std::lower_bound(points.begin(), points.end(), t, [](const auto& p, float value) { return p.time < value; });
    const auto& a = *(hi - 1);
    const auto& b = *hi;
    const float u = (t - a.time) / (b.time - a.time);
    const float v = std::lerp(a.velocity, b.velocity, u);
    const float fraction = u * (a.velocity + v) / (a.velocity + b.velocity);
    return {t, std::lerp(a.x, b.x, fraction), std::lerp(a.y, b.y, fraction), std::lerp(a.heading, b.heading, fraction),
            v, std::lerp(a.omega, b.omega, u)};
}

MotionResult Chassis::followTrajectory(Trajectory profile, int timeout, RamseteConfig cfg, bool async) {
    if (!positive(profile.duration()) || timeout <= 0 || !positive(drivetrain.trackWidth) ||
        std::abs(profile.width() - drivetrain.trackWidth) > 0.01f || !positive(cfg.b) || !positive(cfg.zeta) ||
        !(cfg.maxCommand > 0 && cfg.maxCommand <= 127) || !positive(cfg.positionTolerance) ||
        !positive(cfg.headingTolerance) || !valid(cfg.left) || !valid(cfg.right))
        return MotionResult::Invalid;
    return dispatchMotion(async, timeout, [this, profile = std::move(profile), cfg, timeout] {
        const float radius = profile.width() / 2;
        const float b = cfg.b * 0.0254f * 0.0254f; // RAMSETE b is specified in inverse square metres
        const auto start = pros::millis();
        auto prevTime = start;
        auto prev = origin;
        std::optional<std::uint32_t> inBand;
        outcome = MotionResult::TimedOut;
        while (motionRunning && pros::competition::get_status() == motionCompState) {
            const auto now = pros::millis();
            const auto elapsed = now - start;
            if (elapsed >= static_cast<std::uint32_t>(timeout)) break;
            // A retry resumes at the beginning of the detected no-progress interval.
            const auto clock = paused ? windowStart - start : elapsed - std::min(elapsed, lostMs);
            const float t = clock * 0.001f;
            const auto ref = profile.sample(t);
            reference = ref;
            const auto p = getPose(true);
            const auto current = getOdomTravel();
            const float dt = (now - prevTime) * 0.001f;
            const float measured = dt > 0 ? (current.forward - prev.forward) / dt : 0;
            const float yawRate = dt > 0 ? (current.turnDeg - prev.turnDeg) * rad / dt : 0;
            prev = current;
            prevTime = now;
            const float dx = ref.x - p.x, dy = ref.y - p.y;
            const float along = dx * std::sin(p.theta) + dy * std::cos(p.theta);
            const float right = dx * std::cos(p.theta) - dy * std::sin(p.theta);
            const float err = std::remainder(ref.heading * rad - p.theta, 360 * rad);
            const float sinc = std::abs(err) < 1e-4f ? 1 : std::sin(err) / err;
            const float gain = 2 * cfg.zeta * std::sqrt(ref.omega * ref.omega + b * ref.velocity * ref.velocity);
            float v = ref.velocity * std::cos(err) + gain * along;
            float w = ref.omega + gain * err + b * ref.velocity * sinc * right;
            if (t >= profile.duration()) {
                // RAMSETE gain vanishes at zero reference velocity. Finish longitudinal and heading error.
                const bool arrived =
                    std::hypot(dx, dy) <= cfg.positionTolerance && std::abs(err) <= cfg.headingTolerance * rad;
                if (arrived) {
                    if (!inBand) inBand = now;
                    if (now - *inBand >= cfg.settleMs) {
                        outcome = MotionResult::Reached;
                        return;
                    }
                } else inBand.reset();
                v = arrived ? 0 : std::clamp(3 * along, -10.f, 10.f);
                w = arrived ? 0 : std::clamp(4 * err, -2.f, 2.f);
            }
            const float scale = std::max(1.f, (std::abs(v) + std::abs(w) * radius) / profile.wheelLimit());
            const auto next = profile.sample(t + 0.01f);
            const float accel = (next.velocity - ref.velocity) * 100;
            const float turnAccel = (next.omega - ref.omega) * 100;
            float l =
                effort(cfg.left, (v + w * radius) / scale, accel + turnAccel * radius, measured + yawRate * radius);
            float r =
                effort(cfg.right, (v - w * radius) / scale, accel - turnAccel * radius, measured - yawRate * radius);
            if (!std::isfinite(l) || !std::isfinite(r)) {
                outcome = MotionResult::Invalid;
                return;
            }
            const float ratio = std::max(1.f, std::max(std::abs(l), std::abs(r)) / cfg.maxCommand);
            if (!writeDrive(l / ratio, r / ratio)) return;
            pros::delay(10);
        }
    });
}
} // namespace lemlib
