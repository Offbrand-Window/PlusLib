#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"
#include "naturalHeading.hpp"

void lemlib::Chassis::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params, bool async,
                                 bool heading_lock) {
    if (!std::isfinite(x) || !std::isfinite(y) || (!std::isfinite(theta) && theta != pose::natural) || timeout <= 0 ||
        !std::isfinite(params.maxSpeed) || params.maxSpeed <= 0 || !std::isfinite(params.minSpeed) ||
        !std::isfinite(params.earlyExitRange) || !std::isfinite(params.lead) ||
        !std::isfinite(params.horizontalDrift) || params.horizontalDrift < 0)
        return;
    dispatchMotion(async, timeout, [this, x, y, theta, timeout, params, heading_lock]() mutable {
        params.maxSpeed = std::min(params.maxSpeed, 127.0f);
        params.minSpeed = std::min(std::fabs(params.minSpeed), params.maxSpeed);
        // A queued motion must use its actual starting pose, not the pose when queued.
        const Pose start = getPose();
        if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.theta)) return;
        float bearing = start.theta;
        if (theta == pose::natural || heading_lock || params.headingLock) {
            const double dx = static_cast<double>(x) - start.x, dy = static_cast<double>(y) - start.y;
            if (theta == pose::natural && std::hypot(dx, dy) <= pluslib_detail::naturalCoincident) {
                // No incoming direction and no next point: already at the goal, keep this heading.
                return;
            }
            bearing = pluslib_detail::naturalApproachHeading(start.x, start.y, x, y, params.forwards, start.theta);
            if (theta == pose::natural) theta = bearing;
        }
        if (heading_lock || params.headingLock) {
            MoveToPointParams line {};
            line.forwards = params.forwards;
            line.maxSpeed = params.maxSpeed;
            line.minSpeed = params.minSpeed;
            line.earlyExitRange = params.earlyExitRange;
            runStraightSegment(x, y, bearing, timeout, line, motionCompState, theta);
            return;
        }

        // reset PIDs and exit conditions
        lateralLargeExit.reset();
        lateralSmallExit.reset();
        angularPID.reset();
        angularLargeExit.reset();
        angularSmallExit.reset();

        // calculate target pose in standard form
        Pose target(x, y, M_PI_2 - degToRad(theta));
        if (!params.forwards) target.theta = fmod(target.theta + M_PI, 2 * M_PI); // backwards movement

        // use global horizontalDrift is horizontalDrift is 0
        if (params.horizontalDrift == 0) params.horizontalDrift = drivetrain.horizontalDrift;

        // initialize vars used between iterations
        Pose lastPose = start;
        // Use endpoint distance, independent of lead/carrot projection. The angular
        // controller latches its first actual steering error in MotionSetpoint mode.
        lateralPID.reset(lastPose.distance(target));
        Timer timer(timeout);
        bool close = false;
        bool lateralSettled = false;
        bool chained = false;
        bool prevSameSide = false;
        float prevLateralOut = 0; // previous lateral power
        float prevAngularOut = 0; // previous angular power
        const auto compState = motionCompState;

        // main loop
        while (!timer.isDone() &&
               ((!lateralSettled || (!angularLargeExit.getExit() && !angularSmallExit.getExit())) || !close) &&
               this->motionRunning && pros::competition::get_status() == compState) {
            // update position
            const Pose pose = getPose(true, true);
            if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) break;

            // calculate distance to the target point
            const float distTarget = pose.distance(target);

            // check if the robot is close enough to the target to start settling
            if (distTarget < 7.5 && close == false) {
                close = true;
                params.maxSpeed = std::min(params.maxSpeed, std::max(std::fabs(prevLateralOut), 60.0f));
            }

            // check if the lateral controller has settled
            if (lateralLargeExit.getExit() && lateralSmallExit.getExit()) lateralSettled = true;

            // calculate the carrot point
            Pose carrot = target - Pose(cos(target.theta), sin(target.theta)) * params.lead * distTarget;
            if (close) carrot = target; // settling behavior

            // calculate if the robot is on the same side as the carrot point
            const bool robotSide = (pose.y - target.y) * -sin(target.theta) <=
                                   (pose.x - target.x) * cos(target.theta) + params.earlyExitRange;
            const bool carrotSide = (carrot.y - target.y) * -sin(target.theta) <=
                                    (carrot.x - target.x) * cos(target.theta) + params.earlyExitRange;
            const bool sameSide = robotSide == carrotSide;
            // exit if close
            if (!sameSide && prevSameSide && close && params.minSpeed != 0) {
                chained = true;
                break;
            }
            prevSameSide = sameSide;

            // calculate error
            const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + M_PI;
            const float angularError = close ? angleError(adjustedRobotTheta, target.theta)
                                             : angleError(adjustedRobotTheta, pose.angle(carrot));
            float lateralError = pose.distance(carrot);
            // only use cos when settling
            // otherwise just multiply by the sign of cos
            // maxSlipSpeed takes care of lateralOut
            if (close) lateralError *= cos(angleError(pose.theta, pose.angle(carrot)));
            else lateralError *= sgn(cos(angleError(pose.theta, pose.angle(carrot))));

            // update exit conditions
            lateralSmallExit.update(lateralError);
            lateralLargeExit.update(lateralError);
            angularSmallExit.update(radToDeg(angularError));
            angularLargeExit.update(radToDeg(angularError));

            // get output from PIDs
            float lateralOut = lateralPID.update(lateralError);
            float angularOut = angularPID.update(radToDeg(angularError));

            // apply restrictions on angular speed
            angularOut = std::clamp(angularOut, -params.maxSpeed, params.maxSpeed);

            // apply restrictions on lateral speed
            lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);

            // constrain lateral output by max accel
            if (!close) lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

            // constrain lateral output by the max speed it can travel at without
            // slipping
            const float radius = 1 / fabs(getCurvature(pose, carrot));
            const float maxSlipSpeed(sqrt(params.horizontalDrift * radius * 9.8));
            lateralOut = std::clamp(lateralOut, -maxSlipSpeed, maxSlipSpeed);
            // prioritize angular movement over lateral movement
            const float overturn = fabs(angularOut) + fabs(lateralOut) - params.maxSpeed;
            if (overturn > 0) lateralOut -= lateralOut > 0 ? overturn : -overturn;

            // prevent moving in the wrong direction
            if (params.forwards && !close) lateralOut = std::fmax(lateralOut, 0);
            else if (!params.forwards && !close) lateralOut = std::fmin(lateralOut, 0);

            // constrain lateral output by the minimum speed
            if (params.forwards && lateralOut < fabs(params.minSpeed) && lateralOut > 0)
                lateralOut = fabs(params.minSpeed);
            if (!params.forwards && -lateralOut < fabs(params.minSpeed) && lateralOut < 0)
                lateralOut = -fabs(params.minSpeed);

            // update previous output
            prevAngularOut = angularOut;
            prevLateralOut = lateralOut;

            infoSink()->debug("lateralOut: {} angularOut: {}", lateralOut, angularOut);

            // ratio the speeds to respect the max speed
            float leftPower = lateralOut + angularOut;
            float rightPower = lateralOut - angularOut;
            const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / params.maxSpeed;
            if (ratio > 1) {
                leftPower /= ratio;
                rightPower /= ratio;
            }

            // move the drivetrain
            if (!motionRunning || pros::competition::get_status() != compState) break;
            if (!writeDrive(leftPower, rightPower)) break;

            // delay to save resources
            pros::delay(10);
        }

        // A projected error of zero does not imply that we reached the requested XY.
        if (!timer.isDone() && !chained && outcome == MotionResult::Finished && motionRunning) {
            const auto finalPose = getPose();
            if (finalPose.distance(target) > std::max(lateralSettings.smallError, lateralSettings.largeError))
                outcome = MotionResult::MissedPose;
        }
        // stop the drivetrain
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
    });
}
