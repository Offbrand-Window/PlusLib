#include <algorithm>
#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

namespace {
bool finitePose(lemlib::Pose p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta); }

// Increase magnitude gradually, but let the PID brake immediately rather than
// slewing through the setpoint. In particular, don't carry a fast pivot into a drive.
float limitRise(float desired, float previous, float step) {
    if (previous * desired < 0) previous = 0;
    return std::fabs(desired) <= std::fabs(previous) ? desired : lemlib::slew(desired, previous, step);
}
} // namespace

// Coordinates are field inches. Heading is the fixed physical chassis orientation,
// in clockwise degrees from +Y, *including* reverse travel. This routine never
// re-aims at the endpoint; a side shove cannot be corrected without breaking lock.
// Caller owns the motion reservation and total path budget.
bool lemlib::Chassis::runStraightSegment(float x, float y, float heading, int timeout, MoveToPointParams p,
                                         unsigned int compState, std::optional<float> finalHeading, bool turnOnly) {
    const auto stop = [this] {
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    };
    if (timeout <= 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading) ||
        (finalHeading && !std::isfinite(*finalHeading)) || (turnOnly && !finalHeading) || !std::isfinite(p.maxSpeed) ||
        !std::isfinite(p.minSpeed) || !std::isfinite(p.earlyExitRange) || p.maxSpeed <= 0) {
        stop();
        return false;
    }

    Timer timer(timeout);
    const float cap = std::min(p.maxSpeed, 127.0f);
    const float minimum = std::min(std::fabs(p.minSpeed), cap);
    const float earlyRange = std::fabs(p.earlyExitRange);
    const float radians = degToRad(std::remainder(heading, 360.0f));
    const float ux = std::sin(radians), uy = std::cos(radians);
    const float alignTolerance =
        std::clamp(angularSettings.smallError > 0 ? angularSettings.smallError : 2.0f, 0.5f, 3.0f);
    const float crossTolerance =
        std::max({0.05f, std::fabs(lateralSettings.smallError), std::fabs(lateralSettings.largeError)});
    // A locked move never commands an instantaneous full-power pivot out of rest,
    // even if the original (unlocked) turn controller has slew disabled.
    const float turnRise = angularSettings.slew > 0 ? angularSettings.slew : 8.0f;
    Pose previous = getPose();
    if (!finitePose(previous)) {
        stop();
        return false;
    }
    const float dx0 = x - previous.x, dy0 = y - previous.y;
    const float direction = dx0 * ux + dy0 * uy < 0 ? -1.0f : 1.0f;
    const float initialDistance = std::hypot(dx0, dy0);
    const bool atPoint = initialDistance <= 1e-4f;
    enum class Phase { Align, Drive, FinalTurn };
    Phase phase = (atPoint || turnOnly) ? Phase::FinalTurn : Phase::Align;
    if (phase == Phase::FinalTurn && !finalHeading) {
        stop();
        return true;
    }
    bool success = false;
    float previousTurn = 0, previousLinear = 0;
    lateralPID.reset(initialDistance);
    angularPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();
    angularLargeExit.reset();
    angularSmallExit.reset();

    while (motionRunning && !timer.isDone() && pros::competition::get_status() == compState) {
        const Pose pose = getPose();
        if (!finitePose(pose)) break;
        distTraveled += pose.distance(previous);
        previous = pose;
        const float error = angleError(phase == Phase::FinalTurn ? *finalHeading : heading, pose.theta, false);
        if (phase == Phase::FinalTurn) {
            angularLargeExit.update(error);
            angularSmallExit.update(error);
            if (angularLargeExit.getExit() || angularSmallExit.getExit()) {
                success = true;
                break;
            }
        } else if (phase == Phase::Align && std::fabs(error) <= alignTolerance) {
            phase = Phase::Drive;
            // MotionSetpoint heading-hold targets zero heading deviation. Do
            // not keep the pre-align turn gains while driving along the line.
            angularPID.reset(0);
            previousTurn = 0;
        } else if (phase == Phase::Drive && std::fabs(error) > 12.0f) {
            // Large disturbances are handled in place, not with an uncontrolled arc.
            phase = Phase::Align;
            previousLinear = 0;
            // Reacquire the requested heading without changing the leg
            // distance schedule or carrying integral windup across the stop.
            angularPID.setMotionSetpoint(error);
            lateralPID.reset(initialDistance);
            lateralLargeExit.reset();
            lateralSmallExit.reset();
        }

        float turn = std::clamp(angularPID.update(error), -cap, cap);
        turn = limitRise(turn, previousTurn, turnRise);
        float linear = 0;
        if (phase == Phase::Drive) {
            const float dx = x - pose.x, dy = y - pose.y;
            const float along = dx * ux + dy * uy;
            const float cross = dx * uy - dy * ux;
            const float distanceError = std::hypot(dx, dy);
            if (!std::isfinite(distanceError) || !std::isfinite(along)) break;
            lateralSmallExit.update(distanceError);
            lateralLargeExit.update(distanceError);
            const bool chainExit = minimum > 0 && direction * along <= earlyRange && std::fabs(cross) <= crossTolerance;
            // A latched exit flag alone is not sufficient after a shove or a last-moment
            // heading disturbance. Demand that position and heading are still in band.
            const bool inSmall = lateralSmallExit.getExit() && distanceError <= std::fabs(lateralSettings.smallError);
            const bool inLarge = lateralLargeExit.getExit() && distanceError <= std::fabs(lateralSettings.largeError);
            if ((chainExit || inSmall || inLarge) && std::fabs(error) <= alignTolerance) {
                if (!finalHeading) {
                    success = true;
                    break;
                }
                stop();
                phase = Phase::FinalTurn;
                previousTurn = previousLinear = 0;
                angularPID.reset();
                angularSmallExit.reset();
                angularLargeExit.reset();
                pros::delay(10);
                continue;
            }
            linear = std::clamp(lateralPID.update(along), -cap, cap);
            if (minimum > 0 && linear * direction > 0) linear = direction * std::max(std::fabs(linear), minimum);
            linear = limitRise(linear, previousLinear, std::fabs(lateralSettings.slew));
            // Reserve angular authority while bounding both wheel commands.
            const float room = std::max(0.0f, cap - std::fabs(turn));
            linear = std::clamp(linear, -room, room);
        }
        if (!std::isfinite(turn) || !std::isfinite(linear)) break;
        previousTurn = turn;
        previousLinear = linear;
        if (!motionRunning || pros::competition::get_status() != compState) break;
        drivetrain.leftMotors->move(linear + turn);
        drivetrain.rightMotors->move(linear - turn);
        pros::delay(10);
    }
    stop();
    return success;
}

void lemlib::Chassis::moveDistance(float distance, float theta, int timeout, MoveDistanceParams params, bool async,
                                   bool heading_lock) {
    if (!std::isfinite(distance) || !std::isfinite(theta) || timeout <= 0 || !std::isfinite(params.maxSpeed) ||
        params.maxSpeed <= 0 || !std::isfinite(params.minSpeed) || !std::isfinite(params.earlyExitRange))
        return;
    dispatchMotion(async, [this, distance, theta, timeout, params, heading_lock]() mutable {
        // Resolve the origin only when our turn in the motion queue begins.
        const Pose start = getPose();
        if (distance == 0 || !finitePose(start)) return;
        params.maxSpeed = std::min(params.maxSpeed, 127.0f);
        params.minSpeed = std::min(std::fabs(params.minSpeed), params.maxSpeed);
        params.forwards = params.forwards && distance > 0;
        const float signedTravel = (params.forwards ? 1.0f : -1.0f) * std::fabs(distance);
        const float rad = degToRad(std::remainder(theta, 360.0f));
        const float x = start.x + signedTravel * std::sin(rad);
        const float y = start.y + signedTravel * std::cos(rad);
        if (!std::isfinite(x) || !std::isfinite(y)) return;
        if (heading_lock || params.headingLock) runStraightSegment(x, y, theta, timeout, params, motionCompState);
        else runPointMotion(x, y, timeout, params);
    });
}
