#pragma once

#include <initializer_list>
#include <optional>
#include <vector>

namespace lemlib {
/** @brief A PID's proportional, integral and derivative coefficients. */
struct PIDGains {
        float kP = 0;
        float kI = 0;
        float kD = 0;
};

/** @brief A gain table knot; setpoint is a nonnegative magnitude (inches or degrees for chassis controllers). */
struct GainPoint {
        float setpoint;
        float kP;
        float kI;
        float kD;
};

enum class GainScheduleMode {
    ErrorMagnitude, ///< Interpolate using |error| on every PID update.
    MotionSetpoint ///< Latch the requested motion/phase magnitude once and hold its gains.
};

/**
 * @brief Optional piecewise-linear PID gain table. Construct once, query without allocation.
 *
 * Knots can be supplied in any order and are sorted by setpoint. Duplicate,
 * negative or nonfinite setpoints and nonfinite gains invalidate the whole
 * table. Empty valid and invalid tables both disable scheduling; base PID
 * gains remain usable. Queries clamp below/above the endpoints.
 */
class GainSchedule {
    public:
        GainSchedule() = default;
        GainSchedule(std::initializer_list<GainPoint> points, GainScheduleMode mode = GainScheduleMode::ErrorMagnitude);
        explicit GainSchedule(std::vector<GainPoint> points, GainScheduleMode mode = GainScheduleMode::ErrorMagnitude);

        bool valid() const { return validTable; }

        bool empty() const { return points.empty(); }

        GainScheduleMode mode() const { return strategy; }

        /** @brief Interpolate at |magnitude|, or return fallback for invalid/empty tables and nonfinite keys. */
        PIDGains gainsAt(float magnitude, PIDGains fallback = {}) const;
    private:
        std::vector<GainPoint> points;
        GainScheduleMode strategy = GainScheduleMode::ErrorMagnitude;
        bool validTable = true;
};

class PID {
    public:
        /**
         * @brief Construct a new PID
         *
         * @param kP proportional gain
         * @param kI integral gain
         * @param kD derivative gain
         * @param windupRange integral anti windup range
         * @param signFlipReset whether to reset integral when sign of error flips
         * @param schedule optional gain schedule (empty/invalid preserves the original fixed gains)
         *
         * @b Example
         * @code {.cpp}
         * // create a PID
         * PID pid(5, // kP
         *         0.01, // kI
         *         20, // kD
         *         5, // integral anti windup range
         *         false); // don't reset integral when sign of error flips
         * @endcode
         */
        PID(float kP, float kI, float kD, float windupRange = 0, bool signFlipReset = false,
            GainSchedule schedule = {});

        /**
         * @brief Update the PID
         *
         * @param error target minus position - AKA error
         * @return float output
         *
         * @b Example
         * @code {.cpp}
         * void opcontrol() {
         *     // create a PID
         *     PID pid(5, 0, 20);
         *     // give the pid a test input
         *     // the pid will then return an output
         *     float output = pid.update(10);
         * }
         * @endcode
         */
        float update(float error);

        /**
         * @brief Reset integral, previous error and the fixed-setpoint latch.
         *
         * @b Example
         * @code {.cpp}
         * void opcontrol() {
         *     // create a PID
         *     PID pid(5, 0, 20);
         *     // give the pid a test input
         *     // the pid will then return an output
         *     float output = pid.update(10);
         *     // reset the pid
         *     pid.reset();
         * }
         * @endcode
         */
        void reset();

        /**
         * @brief Reset and explicitly latch a known motion/phase setpoint magnitude.
         *
         * MotionSetpoint mode uses |motionSetpoint|; ErrorMagnitude mode still
         * uses each |error|. A nonfinite setpoint clears the latch, as reset().
         */
        void reset(float motionSetpoint);

        /**
         * @brief Set the MotionSetpoint anchor without resetting accumulated error.
         *
         * Nonfinite input clears the anchor. Without an explicit anchor, the
         * next finite PID update latches its |error| in MotionSetpoint mode.
         */
        void setMotionSetpoint(float magnitude);

        /** @brief Replace the schedule and reset controller state; configure while the controller is idle. */
        void setGainSchedule(GainSchedule schedule);

        const GainSchedule& getGainSchedule() const { return schedule; }
    protected:
        // gains
        const float kP;
        const float kI;
        const float kD;

        // optimizations
        const float windupRange;
        const bool signFlipReset;

        float integral = 0;
        float prevError = 0;
    private:
        GainSchedule schedule;
        std::optional<float> motionSetpoint;
        float integralOutput = 0; // weighted history for scheduled mode
};
} // namespace lemlib