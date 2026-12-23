#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"

namespace lemlib {

// Only the scheduler changes motionRunning from false to true. A caller never
// passes a borrowed vector or stack reference to an RTOS task. Queue operations
// use short critical sections; the drive loop never holds the queue mutex.
void Chassis::dispatchMotion(bool async, std::function<void()> body) {
    auto job = std::make_shared<MotionJob>(std::move(body), pros::competition::get_status());
    mutex.take(TIMEOUT_MAX);
    pendingMotions.push_back(job);
    if (!workerRunning) {
        workerRunning = true;
        auto worker = pros::c::task_create([](void* object) { static_cast<Chassis*>(object)->processMotions(); }, this,
                                           TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "PlusLib motion");
        if (worker == nullptr) {
            // A failed task creation must not leave a phantom motion or strand a waiter.
            pendingMotions.pop_back();
            workerRunning = false;
            job->done = true;
        }
    }
    mutex.give();

    // As in LemLib, even an async call queued behind another movement waits
    // for its own turn. Sync additionally waits for this specific job to exit.
    while (!job->done.load() && !(async && job->started.load())) pros::delay(1);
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
        distTraveled = 0;
        job->started = true;
        mutex.give();

        if (motionRunning && pros::competition::get_status() == job->compState) job->body();

        // Clear outputs even on cancellation, invalid paths or a mode change.
        drivetrain.leftMotors->move(0);
        drivetrain.rightMotors->move(0);
        mutex.take(TIMEOUT_MAX);
        motionRunning = false;
        distTraveled = -1;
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

void Chassis::waitUntil(float distance) {
    mutex.take(TIMEOUT_MAX);
    const auto job = activeMotion ? activeMotion : (pendingMotions.empty() ? nullptr : pendingMotions.front());
    mutex.give();
    // Track a single motion, even if another task queues its successor.
    while (job && !job->done && (!job->started || distTraveled.load() < distance)) pros::delay(5);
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

} // namespace lemlib
