#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.hpp"
#include "naturalHeading.hpp"
#include "waypointParams.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace {
using lemlib::MoveToPathParams;
using lemlib::PathPoint;
using lemlib::Pose;
using lemlib::PosePathPoint;
using namespace pluslib_detail;

constexpr double kDegrees = naturalRadiansPerDegree;
constexpr double kCoincident = naturalCoincident; // inches (route geometry, not positional accuracy)
constexpr size_t kPointBudget = 4096;
constexpr double kSampleStep = 1.5; // maximum arc-length increment, inches

bool finitePose(const Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

enum class Kind { curve, line, pivot };

struct FirstArc {
        Pose destination;
        size_t pointCount;
};

struct PoseRun {
        Kind kind;
        std::vector<PathPoint> points;
        Pose end;
        MoveToPathParams leg;
        bool explicitMinimum;
        bool allowEarly; // explicit early exit requested at this physical waypoint
        std::optional<FirstArc> firstArc {};
        size_t terminalLegFirst = 0;
};

// Cubic Hermite with unit tangent in the chord-length parameter at BOTH ends.
// The points are in field inches and theta is clockwise from +Y. Reversing
// changes the travel tangent by 180 degrees; it never changes the desired body heading.
bool appendHermite(std::vector<PathPoint>& points, const Pose& a, const Pose& b, bool forwards,
                   const lemlib::PathParamsOverride& options, size_t& total) {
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
        points.push_back({static_cast<float>(x), static_cast<float>(y), options});
    }
    points.push_back({b.x, b.y, options}); // exact knot, including the final requested position
    total += n;
    return true;
}

// Resolve all sentinels in one linear pass. A duplicate-position cluster shares
// its two adjacent nonzero travel legs; explicit orientations are never rewritten.
void resolveNatural(const Pose& start, std::vector<PosePathPoint>& knots, const MoveToPathParams& base,
                    bool headingLock, std::vector<std::optional<float>>& departures) {
    Pose prev = start;
    for (size_t i = 0; i < knots.size();) {
        const auto& a = knots[i];
        size_t j = i + 1;
        while (j < knots.size() && std::hypot(double(knots[j].x) - a.x, double(knots[j].y) - a.y) <= kCoincident) ++j;
        const bool haveIn = std::hypot(double(a.x) - prev.x, double(a.y) - prev.y) > kCoincident;
        const bool haveOut = j != knots.size();
        const float in =
            naturalApproachHeading(prev.x, prev.y, a.x, a.y, a.params.forwards.value_or(base.forwards), prev.theta);
        const auto& last = knots[j - 1];
        const float out = haveOut ? naturalApproachHeading(last.x, last.y, knots[j].x, knots[j].y,
                                                           knots[j].params.forwards.value_or(base.forwards), in)
                                  : in;
        const float delta = std::remainder(out - in, 360.0f);
        // At an almost exact reversal there is no useful shared tangent. Avoid
        // a Hermite loop: finish facing into the knot, then pivot before leaving.
        const bool straightCorner = haveIn && haveOut && resolveWaypoint(base, a.params, headingLock).headingLock &&
                                    resolveWaypoint(base, knots[j].params, headingLock).headingLock;
        const bool cusp = !straightCorner && haveIn && haveOut && std::fabs(delta) >= 179.0f;
        float previousHeading = prev.theta;
        for (size_t k = i; k < j; ++k) {
            if (knots[k].theta == lemlib::pose::natural) {
                knots[k].theta = !haveIn && !haveOut           ? previousHeading
                                 : (!haveIn || straightCorner) ? out
                                 : cusp                        ? in
                                                               : in + delta * 0.5f;
                if (cusp && k + 1 == j) departures[k] = out;
            }
            previousHeading = knots[k].theta;
        }
        prev = Pose(last.x, last.y, last.theta);
        i = j;
    }
}

// A curve can change tuning continuously but cannot follow contrary drive
// directions, an in-place pivot, or a locked line with the same controller.
bool planRuns(const Pose& start, const std::vector<PosePathPoint>& poses, MoveToPathParams base, bool headingLock,
              const std::vector<std::optional<float>>& departures, std::vector<PoseRun>& out, size_t& total) {
    Pose prev = start;
    std::vector<PathPoint> curve;
    std::optional<FirstArc> firstArc;
    size_t terminalLegFirst = 0;
    MoveToPathParams lastLeg = base;
    bool lastEarly = false;
    const auto finish = [&] {
        if (!curve.empty()) {
            out.push_back({Kind::curve, std::move(curve), prev, lastLeg, false, lastEarly, firstArc, terminalLegFirst});
            firstArc.reset();
            curve.clear();
        }
    };
    for (size_t i = 0; i < poses.size(); ++i) {
        const auto& knot = poses[i];
        const Pose arrival(knot.x, knot.y, knot.theta);
        const Pose end(knot.x, knot.y, departures[i].value_or(knot.theta));
        const auto leg = normalizeWaypointParams(resolveWaypoint(base, knot.params, headingLock));
        const bool early = knot.params.earlyExitRange.has_value() && leg.minSpeed > 0 && leg.earlyExitRange > 0;
        const double chord = std::hypot(double(knot.x) - prev.x, double(knot.y) - prev.y);
        // Reject an unrepresentable drive displacement before any leg starts.
        if (chord > std::numeric_limits<float>::max()) return false;
        const bool pivot = chord <= kCoincident;
        if (leg.headingLock || (!pivot && leg.forwards != lastLeg.forwards)) finish();
        if (leg.headingLock) {
            out.push_back({pivot ? Kind::pivot : Kind::line, {}, end, leg, knot.params.minSpeed.has_value(), early});
        } else if (pivot) {
            if (std::fabs(std::remainder(double(end.theta) - prev.theta, 360.0)) > 1e-4) {
                finish();
                out.push_back({Kind::pivot, {}, end, leg, knot.params.minSpeed.has_value(), early});
            }
        } else {
            if (curve.empty()) {
                if (total >= kPointBudget) return false;
                curve.push_back({prev.x, prev.y, knot.params});
                ++total;
            }
            terminalLegFirst = firstArc && (knot.params.minSpeed || knot.params.earlyExitRange) ? curve.size() : 0;
            if (!appendHermite(curve, prev, arrival, leg.forwards, knot.params, total)) return false;
            if (!firstArc) firstArc = FirstArc {arrival, curve.size()};
            lastLeg = leg;
            lastEarly = early;
        }
        prev = end;
        if (early || departures[i]) finish();
    }
    finish();
    return true;
}

// Early exit or position tolerance can leave the robot short of the nominal knot.
// Re-seed only the next curve's first arc at its measured pose. Otherwise the
// planner would drive back to the skipped knot before starting the new leg.
bool reseedCurve(PoseRun& run, const Pose& p, size_t& total) {
    const auto& first = *run.firstArc;
    const auto& goal = first.destination;
    const auto settings = run.points.front().params;
    size_t revised = total - first.pointCount;
    if (revised >= kPointBudget) return false;
    std::vector<PathPoint> points {{p.x, p.y, settings}};
    ++revised;
    if (std::hypot(double(goal.x) - p.x, double(goal.y) - p.y) > kCoincident &&
        !appendHermite(points, p, goal, run.leg.forwards, settings, revised))
        return false;
    if (run.terminalLegFirst != 0) run.terminalLegFirst = run.terminalLegFirst - first.pointCount + points.size();
    points.insert(points.end(), run.points.begin() + first.pointCount, run.points.end());
    run.points.swap(points);
    total = revised;
    return true;
}
} // namespace

void lemlib::Chassis::moveToPosePath(std::vector<Pose> poses, int timeout, MoveToPosePathParams params, bool async,
                                     bool heading_lock) {
    if (timeout <= 0 || poses.empty() || poses.size() > kPointBudget) return;
    std::vector<PosePathPoint> knots;
    knots.reserve(poses.size());
    for (const auto& p : poses) knots.push_back({p.x, p.y, p.theta});
    moveToPosePath(std::move(knots), timeout, params, async, heading_lock);
}

void lemlib::Chassis::moveToPosePath(std::vector<PosePathPoint> poses, int timeout, MoveToPosePathParams params,
                                     bool async, bool heading_lock) {
    using namespace pluslib_detail;
    if (timeout <= 0 || poses.empty() || poses.size() > kPointBudget || !validWaypointParams(params)) return;
    for (const auto& p : poses) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || (!std::isfinite(p.theta) && p.theta != pose::natural) ||
            !validWaypointParams(resolveWaypoint(params, p.params, heading_lock)))
            return;
    }

    dispatchMotion(async, timeout, [this, poses = std::move(poses), timeout, params, heading_lock]() mutable {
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
        std::vector<std::optional<float>> departures(poses.size());
        resolveNatural(start, poses, params, heading_lock, departures);
        std::vector<PoseRun> runs;
        size_t total = 0;
        if (!planRuns(start, poses, params, heading_lock, departures, runs, total)) return;

        for (auto& run : runs) {
            int left = remaining();
            if (!left) return;
            auto leg = run.leg;
            const bool protect = &run != &runs.back() && !run.allowEarly;
            if (protect) {
                // The terminal allowance of the whole path must not cause a
                // premature reverse or pivot at an ordinary interior waypoint.
                leg.earlyExitRange = 0;
                if (run.kind != Kind::curve && !run.explicitMinimum) leg.minSpeed = 0;
            }
            if (run.kind == Kind::curve) {
                if (&run != &runs.front()) {
                    const Pose live = getPose();
                    if (!finitePose(live) || !reseedCurve(run, live, total)) return;
                    left = remaining();
                    if (!left) return;
                }
                auto rawBase = params; // clamp only AFTER resolving a waypoint's fields
                rawBase.forwards = leg.forwards;
                rawBase.headingLock = false;
                if (protect) {
                    if (!run.points.back().params.minSpeed) run.points.back().params.minSpeed = 0;
                    run.points.back().params.earlyExitRange = 0;
                }
                if (!runCoordinatePursuit(run.points, left, rawBase, state, run.terminalLegFirst)) return;
                left = remaining();
            }
            const Pose p = getPose();
            if (!left || !finitePose(p)) return;
            const MoveToPointParams straight {leg.forwards, leg.maxSpeed, leg.minSpeed, leg.earlyExitRange};
            if (run.kind == Kind::line) {
                if (std::hypot(double(run.end.x) - p.x, double(run.end.y) - p.y) > std::numeric_limits<float>::max())
                    return;
                const float body = naturalApproachHeading(p.x, p.y, run.end.x, run.end.y, leg.forwards, p.theta);
                if (!runStraightSegment(run.end.x, run.end.y, body, left, straight, state, run.end.theta)) return;
            } else if (!runStraightSegment(p.x, p.y, p.theta, left, straight, state, run.end.theta, true)) return;
        }
    });
}
