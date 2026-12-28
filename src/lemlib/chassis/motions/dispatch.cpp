#include "lemlib/chassis/chassis.hpp"
#include <algorithm>
#include <cmath>
#include <mutex>
#include "pros/misc.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"

namespace lemlib {

// Only the scheduler changes motionRunning from false to true. A caller never
// passes a borrowed vector or stack reference to an RTOS task. Queue operations
// use short critical sections; the drive loop never holds the queue mutex.
MotionResult Chassis::dispatchMotion(bool async, int timeout, std::function<void()> body) {
    auto job = std::make_shared<MotionJob>(std::move(body), pros::competition::get_status());
    mutex.take(TIMEOUT_MAX);
    job->deadline = timeout;
    pendingMotions.push_back(job);
    if (!workerRunning) {
        workerRunning = true;
        auto worker = pros::c::task_create([](void* object) { static_cast<Chassis*>(object)->processMotions(); }, this,
                                           TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "PlusLib motion");
        if (worker == nullptr) {
            // A failed task creation must not leave a phantom motion or strand a waiter.
            pendingMotions.pop_back();
            workerRunning = false;
            job->result = MotionResult::Invalid;
            lastResult = job->result;
            job->done = true;
        }
    }
    mutex.give();

    // As in LemLib, even an async call queued behind another movement waits
    // for its own turn. Sync additionally waits for this specific job to exit.
    while (!job->done.load() && !(async && job->started.load())) pros::delay(1);
    return job->done.load() ? job->result : MotionResult::Running;
}

void Chassis::processMotions() {
    for (;;) {
        mutex.take(TIMEOUT_MAX);
        if (pendingMotions.empty()) {
            workerRunning = false;
            mutex.give();
            return;
        }
        auto job = std::move(pendingMotions.front());
        pendingMotions.pop_front();
        activeMotion = job;
        motionCompState = job->compState;
        motionRunning = !(motionCompState & COMPETITION_DISABLED) && motionCompState == pros::competition::get_status();
        origin = getOdomTravel();
        angularProgress = watching = paused = false;
        lostMs = retries = 0;
        reference.reset();
        ++motionId;
        outcome = MotionResult::Finished;
        lastResult = MotionResult::Running;
        const auto start = pros::millis();
        job->started = true;
        mutex.give();

        if (motionRunning && pros::competition::get_status() == job->compState) job->body();

        // Clear outputs even on cancellation, invalid paths or a mode change.
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
        const auto end = getOdomTravel();
        job->progress = angularProgress ? std::abs(end.turnDeg - origin.turnDeg) : end.inches - origin.inches;
        mutex.take(TIMEOUT_MAX);
        if ((job->compState & COMPETITION_DISABLED) || job->compState != pros::competition::get_status())
            outcome = MotionResult::ModeChanged;
        else if (!motionRunning) outcome = MotionResult::Canceled;
        else if (outcome == MotionResult::Finished && job->deadline > 0 &&
                 pros::millis() - start >= static_cast<uint32_t>(job->deadline))
            outcome = MotionResult::TimedOut;
        job->result = outcome;
        lastResult = outcome;
        record(0, 0, outcome);
        motionRunning = false;
        activeMotion.reset();
        const bool finished = pendingMotions.empty();
        if (finished) workerRunning = false;
        mutex.give();
        job->done = true;
        if (finished) return;
    }
}

void Chassis::cancelMotion() {
    mutex.take(TIMEOUT_MAX);
    if (activeMotion) motionRunning = false;
    else if (!pendingMotions.empty()) {
        pendingMotions.front()->done = true;
        pendingMotions.pop_front();
    }
    mutex.give();
    pros::delay(10);
}

void Chassis::cancelAllMotions() {
    mutex.take(TIMEOUT_MAX);
    motionRunning = false;
    for (const auto& job : pendingMotions) job->done = true;
    pendingMotions.clear();
    mutex.give();
    pros::delay(10);
}

void Chassis::waitUntil(float distance) { (void)waitForTravel(distance); }

bool Chassis::waitForTravel(float distance) {
    if (!std::isfinite(distance) || distance < 0) return false;
    mutex.take(TIMEOUT_MAX);
    const auto job = activeMotion ? activeMotion : (pendingMotions.empty() ? nullptr : pendingMotions.front());
    mutex.give();
    // Track a single motion, even if another task queues its successor.
    if (!job) return false;
    while (!job->done && (!job->started || job->progress.load() < distance)) pros::delay(5);
    return job->started && job->progress.load() >= distance;
}

void Chassis::waitUntilDone() {
    mutex.take(TIMEOUT_MAX);
    const auto last = pendingMotions.empty() ? activeMotion : pendingMotions.back();
    const auto first = activeMotion;
    mutex.give();
    // A cancel-all can complete queued slots before the active worker stops.
    while ((first && !first->done) || (last && !last->done)) pros::delay(5);
}

bool Chassis::isInMotion() const { return motionRunning.load(); }

bool Chassis::setStallPolicy(StallPolicy policy) {
    std::lock_guard guard(mutex);
    if (workerRunning ||
        (policy.windowMs &&
         (policy.windowMs < 50 || policy.windowMs > 60000 || !(policy.minCommand > 0 && policy.minCommand <= 127) ||
          !(policy.minTravel > 0 && policy.minTravel < 100) || !(policy.minTurnDeg > 0 && policy.minTurnDeg <= 360) ||
          policy.retryPauseMs > 5000)))
        return false;
    stall = policy;
    return true;
}

// Worker-only. Use independent encoder/IMU travel, never a field correction, for progress.
bool Chassis::writeDrive(float left, float right, bool turning, std::optional<DriveSide> locked) {
    if (!motionRunning || pros::competition::get_status() != motionCompState) return false;
    if (!std::isfinite(left) || !std::isfinite(right)) {
        outcome = MotionResult::Invalid;
        return false;
    }
    angularProgress = turning;
    const auto travel = getOdomTravel();
    activeMotion->progress = turning ? std::abs(travel.turnDeg - origin.turnDeg) : travel.inches - origin.inches;
    if (stall.windowMs) {
        const auto now = pros::millis();
        if (paused && now - pauseStart >= stall.retryPauseMs) paused = false;
        if (paused || std::max(std::abs(left), std::abs(right)) < stall.minCommand) watching = false;
        else if (!watching || travel.inches - anchor.inches >= stall.minTravel ||
                 std::abs(travel.turnDeg - anchor.turnDeg) >= stall.minTurnDeg) {
            anchor = travel;
            windowStart = now;
            watching = true;
        } else if (now - windowStart >= stall.windowMs) {
            if (retries || !stall.retryPauseMs) {
                outcome = MotionResult::Stalled;
                return false;
            }
            ++retries;
            paused = true;
            watching = false;
            pauseStart = now;
            lostMs = now - windowStart + stall.retryPauseMs;
        }
        if (paused) left = right = 0;
    }
    if (locked == DriveSide::LEFT) drivetrain.leftMotors->brake();
    else drivetrain.leftMotors->move(left);
    if (locked == DriveSide::RIGHT) drivetrain.rightMotors->brake();
    else drivetrain.rightMotors->move(right);
    record(left, right, MotionResult::Running);
    return true;
}
} // namespace lemlib
