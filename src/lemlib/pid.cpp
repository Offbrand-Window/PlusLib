#include "pid.hpp"
#include "util.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace lemlib {
GainSchedule::GainSchedule(std::initializer_list<GainPoint> points, GainScheduleMode mode)
    : GainSchedule(std::vector<GainPoint>(points), mode) {}

GainSchedule::GainSchedule(std::vector<GainPoint> points, GainScheduleMode mode)
    : points(std::move(points)),
      strategy(mode) {
    validTable = (strategy == GainScheduleMode::ErrorMagnitude || strategy == GainScheduleMode::MotionSetpoint) &&
                 std::all_of(this->points.begin(), this->points.end(), [](const GainPoint& p) {
                     return std::isfinite(p.setpoint) && p.setpoint >= 0 && std::isfinite(p.kP) &&
                            std::isfinite(p.kI) && std::isfinite(p.kD);
                 });
    if (validTable) {
        std::sort(this->points.begin(), this->points.end(),
                  [](const GainPoint& a, const GainPoint& b) { return a.setpoint < b.setpoint; });
        validTable =
            std::adjacent_find(this->points.begin(), this->points.end(), [](const GainPoint& a, const GainPoint& b) {
                return a.setpoint == b.setpoint;
            }) == this->points.end();
    }
    if (!validTable) this->points.clear();
}

PIDGains GainSchedule::gainsAt(float magnitude, PIDGains fallback) const {
    if (!validTable || points.empty() || !std::isfinite(magnitude)) return fallback;
    magnitude = std::fabs(magnitude);
    if (magnitude <= points.front().setpoint) return {points.front().kP, points.front().kI, points.front().kD};
    if (magnitude >= points.back().setpoint) return {points.back().kP, points.back().kI, points.back().kD};
    const auto hi = std::lower_bound(points.begin(), points.end(), magnitude,
                                     [](const GainPoint& p, float x) { return p.setpoint < x; });
    const auto& lo = *(hi - 1);
    const float t = (magnitude - lo.setpoint) / (hi->setpoint - lo.setpoint);
    return {std::lerp(lo.kP, hi->kP, t), std::lerp(lo.kI, hi->kI, t), std::lerp(lo.kD, hi->kD, t)};
}

PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset, GainSchedule schedule)
    : kP(kP),
      kI(kI),
      kD(kD),
      windupRange(windupRange),
      signFlipReset(signFlipReset),
      schedule(std::move(schedule)) {}

float PID::update(const float error) {
    if (!schedule.empty()) {
        if (!std::isfinite(error)) return 0;
        const bool fixed = schedule.mode() == GainScheduleMode::MotionSetpoint;
        const float magnitude = fixed && motionSetpoint ? *motionSetpoint : std::fabs(error);
        const PIDGains gains = schedule.gainsAt(magnitude, {kP, kI, kD});
        // Integrate the *weighted* error instead of rescaling all history by
        // the current kI. A gain knot cannot by itself cause a jump in I.
        float nextIntegral = integralOutput + gains.kI * error;
        if (signFlipReset && sgn(error) != sgn(prevError)) nextIntegral = 0;
        if (std::fabs(error) > windupRange && windupRange != 0) nextIntegral = 0;
        const float output = error * gains.kP + nextIntegral + (error - prevError) * gains.kD;
        if (!std::isfinite(nextIntegral) || !std::isfinite(output)) return 0;
        if (fixed && !motionSetpoint) motionSetpoint = magnitude;
        integralOutput = nextIntegral;
        prevError = error;
        return output;
    }
    // No schedule: preserve upstream arithmetic and reset behavior exactly.
    // calculate integral
    integral += error;
    if (sgn(error) != sgn((prevError)) && signFlipReset) integral = 0;
    if (fabs(error) > windupRange && windupRange != 0) integral = 0;

    // calculate derivative
    const float derivative = error - prevError;
    prevError = error;

    // calculate output
    return error * kP + integral * kI + derivative * kD;
}

void PID::reset() {
    integral = 0;
    prevError = 0;
    integralOutput = 0;
    motionSetpoint.reset();
}

void PID::reset(float setpoint) {
    reset();
    setMotionSetpoint(setpoint);
}

void PID::setMotionSetpoint(float magnitude) {
    if (std::isfinite(magnitude)) motionSetpoint = std::fabs(magnitude);
    else motionSetpoint.reset();
}

void PID::setGainSchedule(GainSchedule newSchedule) {
    schedule = std::move(newSchedule);
    reset();
}
} // namespace lemlib