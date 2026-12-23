// The implementation below is mostly based off of
// the document written by Dawgma
// Here is a link to the original document
// https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf

#include <cmath>
#include <cerrno>
#include <cctype>
#include <cstdlib>
#include <limits>
#include <vector>
#include <string>
#include "pros/misc.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"

namespace {
// PROS builds do not rely on C++ exceptions. Parse the whole asset before
// moving: a malformed later row must not execute a valid prefix.
bool parseCell(const std::string& row, std::size_t& at, float& value) {
    const char* begin = row.c_str() + at;
    char* end = nullptr;
    errno = 0;
    value = std::strtof(begin, &end);
    if (end == begin || errno == ERANGE || !std::isfinite(value)) return false;
    at = static_cast<std::size_t>(end - row.c_str());
    while (at < row.size() && std::isspace(static_cast<unsigned char>(row[at]))) ++at;
    return true;
}

std::vector<lemlib::Pose> getData(const asset& path) {
    const std::string data(reinterpret_cast<const char*>(path.buf), path.size);
    std::vector<lemlib::Pose> result;
    for (std::size_t start = 0; start < data.size();) {
        const auto end = data.find('\n', start);
        std::string row = data.substr(start, end == std::string::npos ? data.size() - start : end - start);
        if (!row.empty() && row.back() == '\r') row.pop_back();
        if (row == "endData") return result; // export metadata can follow
        std::size_t at = 0;
        lemlib::Pose sample(0, 0, 0);
        if (!parseCell(row, at, sample.x) || at >= row.size() || row[at++] != ',' || !parseCell(row, at, sample.y) ||
            at >= row.size() || row[at++] != ',' || !parseCell(row, at, sample.theta) || at != row.size())
            return {};
        result.push_back(sample);
        if (end == std::string::npos) break;
        start = end + 1;
    }
    // Hand-authored files may omit endData if a zero-speed endpoint is present.
    if (result.empty() || result.back().theta != 0) return {};
    return result;
}

/**
 * @brief find the closest point on the path to the robot
 *
 * @param pose the current pose of the robot
 * @param path the path to follow
 * @return int index to the closest point
 */
int findClosest(lemlib::Pose pose, const std::vector<lemlib::Pose>& path) {
    int closestPoint = 0;
    float closestDist = std::numeric_limits<float>::infinity();

    // loop through all path points
    for (int i = 0; i < path.size(); i++) {
        const float dist = pose.distance(path.at(i));
        if (dist < closestDist) { // new closest point
            closestDist = dist;
            closestPoint = i;
        }
    }

    return closestPoint;
}

/**
 * @brief Function that finds the intersection point between a circle and a line
 *
 * @param p1 start point of the line
 * @param p2 end point of the line
 * @param pos position of the robot
 * @param path the path to follow
 * @return float how far along the line the
 */
float circleIntersect(lemlib::Pose p1, lemlib::Pose p2, lemlib::Pose pose, float lookaheadDist) {
    // calculations
    // uses the quadratic formula to calculate intersection points
    lemlib::Pose d = p2 - p1;
    lemlib::Pose f = p1 - pose;
    float a = d * d;
    float b = 2 * (f * d);
    float c = (f * f) - lookaheadDist * lookaheadDist;
    float discriminant = b * b - 4 * a * c;

    // if a possible intersection was found
    if (a > 0 && discriminant >= 0) {
        discriminant = sqrt(discriminant);
        float t1 = (-b - discriminant) / (2 * a);
        float t2 = (-b + discriminant) / (2 * a);

        // prioritize further down the path
        if (t2 >= 0 && t2 <= 1) return t2;
        else if (t1 >= 0 && t1 <= 1) return t1;
    }

    // no intersection found
    return -1;
}

/**
 * @brief returns the lookahead point
 *
 * @param lastLookahead - the last lookahead point
 * @param pose - the current position of the robot
 * @param path - the path to follow
 * @param closest - the index of the point closest to the robot
 * @param lookaheadDist - the lookahead distance of the algorithm
 */
lemlib::Pose lookaheadPoint(lemlib::Pose lastLookahead, lemlib::Pose pose, const std::vector<lemlib::Pose>& path,
                            int closest, float lookaheadDist) {
    // optimizations applied:
    // only consider intersections that have an index greater than or equal to the point closest
    // to the robot
    // and intersections that have an index greater than or equal to the index of the last
    // lookahead point
    const int start = std::max(closest, int(lastLookahead.theta));
    for (int i = start; i < path.size() - 1; i++) {
        lemlib::Pose lastPathPose = path.at(i);
        lemlib::Pose currentPathPose = path.at(i + 1);

        float t = circleIntersect(lastPathPose, currentPathPose, pose, lookaheadDist);

        if (t != -1) {
            lemlib::Pose lookahead = lastPathPose.lerp(currentPathPose, t);
            lookahead.theta = i;
            return lookahead;
        }
    }

    // robot deviated from path, use last lookahead point
    return lastLookahead;
}

/**
 * @brief Get the curvature of a circle that intersects the robot and the lookahead point
 *
 * @param pos the position of the robot
 * @param heading the heading of the robot
 * @param lookahead the lookahead point
 * @return float curvature
 */
float findLookaheadCurvature(lemlib::Pose pose, float heading, lemlib::Pose lookahead) {
    const float dx = lookahead.x - pose.x, dy = lookahead.y - pose.y;
    const float dist2 = dx * dx + dy * dy;
    return dist2 > 1e-8f ? 2 * (std::sin(heading) * dx - std::cos(heading) * dy) / dist2 : 0;
}
} // namespace

void lemlib::Chassis::follow(const asset& path, float lookahead, int timeout, bool forwards, bool async,
                             bool heading_lock) {
    if (!path.buf || path.size == 0 || timeout <= 0 || !std::isfinite(lookahead) || lookahead <= 0) return;
    // Own parsed samples even for a caller-provided buffer whose lifetime ends on return.
    auto pathPoints = getData(path);
    if (pathPoints.empty()) {
        infoSink()->error("Empty or malformed path asset; skipping motion");
        return;
    }
    dispatchMotion(async, [this, pathPoints = std::move(pathPoints), lookahead, timeout, forwards, heading_lock]() {
        if (heading_lock) {
            const std::uint32_t start = pros::millis();
            MoveToPointParams leg {};
            leg.forwards = forwards;
            float speed = std::fabs(pathPoints.front().theta);
            for (const Pose& point : pathPoints) {
                const auto elapsed = pros::millis() - start;
                if (!motionRunning || pros::competition::get_status() != motionCompState ||
                    elapsed >= static_cast<std::uint32_t>(timeout) || !std::isfinite(speed) ||
                    !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.theta))
                    return;
                const Pose p = getPose();
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) return;
                const float dx = point.x - p.x, dy = point.y - p.y;
                if (std::hypot(dx, dy) > 1e-4f) {
                    if (speed <= 0) return;
                    leg.maxSpeed = std::min(speed, 127.0f);
                    const float bearing = radToDeg(std::atan2(dx, dy)) + (forwards ? 0.0f : 180.0f);
                    if (!runStraightSegment(point.x, point.y, bearing, timeout - static_cast<int>(elapsed), leg,
                                            motionCompState))
                        return;
                }
                speed = std::fabs(point.theta);
                if (speed == 0) return;
            }
            return;
        }
        Pose pose = this->getPose(true);
        Pose lastPose = pose;
        Pose lookaheadPose(0, 0, 0);
        Pose lastLookahead = pathPoints.at(0);
        lastLookahead.theta = 0;
        // Traditional asset pursuit uses its authored velocity profile and
        // geometric curvature directly, not lateral or angular PID feedback.
        // PID gain schedules apply to the heading-locked path above or to
        // moveToPath/moveToPosePath rather than changing these authored speeds.
        float curvature;
        float targetVel;
        int closestPoint;
        float leftInput = 0;
        float rightInput = 0;
        float prevVel = 0;
        const auto compState = motionCompState;
        distTraveled = 0;

        // loop until the robot is within the end tolerance
        for (int i = 0; i < timeout / 10 && pros::competition::get_status() == compState && this->motionRunning; i++) {
            // get the current position of the robot
            pose = this->getPose(true);
            if (!forwards) pose.theta -= M_PI;

            // update completion vars
            distTraveled += pose.distance(lastPose);
            lastPose = pose;

            // find the closest point on the path to the robot
            closestPoint = findClosest(pose, pathPoints);
            // if the robot is at the end of the path, then stop
            if (pathPoints.at(closestPoint).theta == 0) break;

            // find the lookahead point
            lookaheadPose = lookaheadPoint(lastLookahead, pose, pathPoints, closestPoint, lookahead);
            lastLookahead = lookaheadPose; // update last lookahead position

            // get the curvature of the arc between the robot and the lookahead point
            float curvatureHeading = M_PI / 2 - pose.theta;
            curvature = findLookaheadCurvature(pose, curvatureHeading, lookaheadPose);

            // get the target velocity of the robot
            targetVel = pathPoints.at(closestPoint).theta;
            targetVel = slew(targetVel, prevVel, lateralSettings.slew);
            prevVel = targetVel;

            // calculate target left and right velocities
            float targetLeftVel = targetVel * (2 + curvature * drivetrain.trackWidth) / 2;
            float targetRightVel = targetVel * (2 - curvature * drivetrain.trackWidth) / 2;

            // ratio the speeds to respect the max speed
            float ratio = std::max(std::fabs(targetLeftVel), std::fabs(targetRightVel)) / 127;
            if (ratio > 1) {
                targetLeftVel /= ratio;
                targetRightVel /= ratio;
            }

            if (!motionRunning || pros::competition::get_status() != compState) break;
            // move the drivetrain
            if (forwards) {
                drivetrain.leftMotors->move(targetLeftVel);
                drivetrain.rightMotors->move(targetRightVel);
            } else {
                drivetrain.leftMotors->move(-targetRightVel);
                drivetrain.rightMotors->move(-targetLeftVel);
            }

            pros::delay(10);
        }

        // stop the robot
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    });
}
