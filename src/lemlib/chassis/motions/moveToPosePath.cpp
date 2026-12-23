#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace {
using lemlib::PathPoint;
using lemlib::Pose;

constexpr double kDegrees = 0.017453292519943295769;
constexpr double kCoincident = 1e-4; // inches (route geometry, not positional accuracy)
constexpr size_t kPointBudget = 4096;
constexpr double kSampleStep = 1.5; // maximum arc-length increment, inches

bool finitePose(const Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

struct PoseRun {
        std::vector<PathPoint> points;
        float endHeading;
};

// Cubic Hermite with unit tangent in the chord-length parameter at BOTH ends.
// The points are in field inches and theta is clockwise from +Y. Reversing
// changes the travel tangent by 180 degrees; it never changes the desired body heading.
bool appendHermite(std::vector<PathPoint>& points, const Pose& a, const Pose& b, bool forwards, size_t& total) {
    const double dx = static_cast<double>(b.x) - a.x;
    const double dy = static_cast<double>(b.y) - a.y;
    const double chord = std::hypot(dx, dy);
    const double t0 = std::remainder(static_cast<double>(a.theta), 360.0) * kDegrees;
    const double t1 = std::remainder(static_cast<double>(b.theta), 360.0) * kDegrees;
    const double tangent = forwards ? chord : -chord;
    const double tx0 = tangent * std::sin(t0), ty0 = tangent * std::cos(t0);
    const double tx1 = tangent * std::sin(t1), ty1 = tangent * std::cos(t1);
    // Bezier derivative lies in the convex hull of the three derivative controls.
    const double maxRate = std::max(chord, std::hypot(3 * dx - tx0 - tx1, 3 * dy - ty0 - ty1));
    const double needed = std::max(4.0, std::ceil(maxRate / kSampleStep));
    if (!std::isfinite(needed) || needed > kPointBudget - total) return false;
    const size_t n = static_cast<size_t>(needed);
    for (size_t i = 1; i < n; ++i) {
        const double u = static_cast<double>(i) / n, v = 1.0 - u;
        const double blend = u * u * (3.0 - 2.0 * u);
        const double x = a.x + blend * dx + u * v * v * tx0 - u * u * v * tx1;
        const double y = a.y + blend * dy + u * v * v * ty0 - u * u * v * ty1;
        if (std::abs(x) > std::numeric_limits<float>::max() || std::abs(y) > std::numeric_limits<float>::max())
            return false;
        points.push_back({static_cast<float>(x), static_cast<float>(y)});
    }
    points.push_back({b.x, b.y}); // exact knot, including the final requested position
    total += n;
    return true;
}

// Consecutive duplicate locations with distinct headings explicitly request a
// pivot. Distinct knots stay in one continuous curve (no stop or PID reset).
bool planRuns(const Pose& start, const std::vector<Pose>& poses, bool forwards, std::vector<PoseRun>& out) {
    Pose prev = start;
    std::vector<PathPoint> run;
    size_t total = 0;
    for (const Pose& next : poses) {
        const double d = std::hypot(static_cast<double>(next.x) - prev.x, static_cast<double>(next.y) - prev.y);
        if (d <= kCoincident) {
            if (std::abs(std::remainder(static_cast<double>(next.theta) - prev.theta, 360.0)) > 1e-4) {
                if (!run.empty()) {
                    out.push_back({std::move(run), prev.theta});
                    run.clear();
                }
                out.push_back({{}, next.theta}); // turn without translating
            }
        } else {
            if (run.empty()) {
                if (total >= kPointBudget) return false;
                run.push_back({prev.x, prev.y});
                ++total;
            }
            if (!appendHermite(run, prev, next, forwards, total)) return false;
        }
        prev = next;
    }
    if (!run.empty()) out.push_back({std::move(run), prev.theta});
    return true;
}
} // namespace

void lemlib::Chassis::moveToPosePath(std::vector<Pose> poses, int timeout, MoveToPosePathParams params, bool async,
                                     bool heading_lock) {
    // Validate the entire request before reserving a motion or commanding motors.
    if (timeout <= 0 || poses.empty() || poses.size() > kPointBudget ||
        !std::all_of(poses.begin(), poses.end(), finitePose) || !std::isfinite(params.maxSpeed) ||
        params.maxSpeed <= 0 || !std::isfinite(params.minSpeed) || !std::isfinite(params.earlyExitRange) ||
        !std::isfinite(params.lookahead) || params.lookahead <= 0)
        return;
    params.maxSpeed = std::min<float>(127, params.maxSpeed);
    params.minSpeed = std::min<float>(std::fabs(params.minSpeed), params.maxSpeed);
    params.earlyExitRange = std::fabs(params.earlyExitRange);

    dispatchMotion(async, [this, poses = std::move(poses), timeout, params, heading_lock] {
        const std::uint32_t startMs = pros::millis();
        const std::uint8_t state = motionCompState;
        const auto remaining = [&] {
            const std::uint32_t elapsed = pros::millis() - startMs;
            if (!motionRunning || pros::competition::get_status() != state ||
                elapsed >= static_cast<std::uint32_t>(timeout))
                return 0;
            return timeout - static_cast<int>(elapsed);
        };
        const Pose start = getPose();
        if (!finitePose(start)) return;

        MoveToPointParams straight {};
        straight.forwards = params.forwards;
        straight.maxSpeed = params.maxSpeed;
        straight.minSpeed = params.minSpeed;
        straight.earlyExitRange = params.earlyExitRange;
        if (heading_lock || params.headingLock) {
            // Differential drive cannot track arbitrary body yaw on a straight
            // translation: align to the line, drive, then pivot to each knot's theta.
            Pose prev = start;
            for (const Pose& next : poses) {
                const bool pivotOnly = std::hypot(static_cast<double>(next.x) - prev.x,
                                                  static_cast<double>(next.y) - prev.y) <= kCoincident;
                const Pose p = getPose();
                const int left = remaining();
                if (!finitePose(p) || !left) return;
                const double dx = static_cast<double>(next.x) - p.x, dy = static_cast<double>(next.y) - p.y;
                const float heading =
                    std::hypot(dx, dy) <= kCoincident
                        ? p.theta
                        : static_cast<float>(std::atan2(dx, dy) / kDegrees + (params.forwards ? 0.0 : 180.0));
                auto leg = straight;
                if (&next != &poses.back()) {
                    leg.minSpeed = 0;
                    leg.earlyExitRange = 0;
                }
                if (!runStraightSegment(next.x, next.y, heading, left, leg, state, next.theta, pivotOnly)) return;
                prev = next;
            }
            return;
        }

        std::vector<PoseRun> runs;
        if (!planRuns(start, poses, params.forwards, runs)) return;
        for (const PoseRun& run : runs) {
            int left = remaining();
            if (!left) return;
            auto leg = params;
            if (&run != &runs.back()) {
                leg.minSpeed = 0;
                leg.earlyExitRange = 0;
            }
            // Each continuous curved run uses arc-length lateral scheduling;
            // duplicate-position pivots and terminal turns pick their own angular
            // motion setpoints inside the shared straight-segment controller.
            if (!run.points.empty() && !runCoordinatePursuit(run.points, left, leg, state)) return;
            left = remaining();
            const Pose p = getPose();
            if (!left || !finitePose(p)) return;
            // Pure pivot: never translate back toward the previous odom reading.
            if (!runStraightSegment(p.x, p.y, p.theta, left, straight, state, run.endHeading, true)) return;
        }
    });
}
