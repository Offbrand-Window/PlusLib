// Included from motion_checks.cpp. These stalled-plant tests inspect the
// actual motor commands so incorrect schedule anchors cannot pass merely
// because a motion eventually converges with either gain.
{
    using lemlib::AngularDirection;
    using lemlib::DriveSide;
    using lemlib::GainSchedule;
    using lemlib::GainScheduleMode;
    const GainSchedule linearSchedule({{0, 0, 0, 0}, {9, 0, 0, 0}, {10, 2, 0, 0}},
                                      GainScheduleMode::MotionSetpoint);
    const GainSchedule angularSchedule({{0, .25, 0, 0}, {10, 1, 0, 0}, {100, 1, 0, 0}, {200, .2, 0, 0}},
                                       GainScheduleMode::MotionSetpoint);
    const lemlib::ControllerSettings linear(0, 0, 0, 0, .5, 10, 1, 40, 0, linearSchedule);
    const lemlib::ControllerSettings angular(0, 0, 0, 0, 1, 10, 2, 40, 127, angularSchedule);
    lemlib::Chassis scheduled({&l, &r, 12, 3.25, 300, 12}, linear, angular,
                              {nullptr, nullptr, nullptr, nullptr, nullptr}, nullptr, nullptr);
    lemlib::Chassis linearOnly({&l, &r, 12, 3.25, 300, 12}, linear,
                               {0, 0, 0, 0, 1, 10, 2, 40, 0},
                               {nullptr, nullptr, nullptr, nullptr, nullptr}, nullptr, nullptr);
    const auto forwardPower = [](const Frame& f) { return (f.l + f.r) / 2; };
    const auto turnPower = [](const Frame& f) { return (f.l - f.r) / 2; };
    run("point schedule anchors geometric distance, not projected error", [&] {
        reset(0, 0, 60);
        stalled = true;
        linearOnly.moveToPoint(0, 12, 30, {}, false);
        stopped(linearOnly);
        require(trace.size() > 1 && std::abs(forwardPower(trace[1]) - 12) <= 1,
                "forward point used projected 6-inch distance instead of 12-inch anchor");
        reset(0, 0, 120);
        stalled = true;
        linearOnly.moveToPoint(0, 12, 30, {.forwards = false}, false);
        stopped(linearOnly);
        require(trace.size() > 1 && std::abs(forwardPower(trace[1]) + 12) <= 1,
                "reverse point did not use unsigned geometric distance anchor");
    });
    run("pose schedule anchors endpoint distance rather than moving carrot", [&] {
        reset();
        stalled = true;
        linearOnly.moveToPose(0, 12, 0, 30, {.lead = .5}, false);
        stopped(linearOnly);
        require(trace.size() > 1 && std::abs(forwardPower(trace[1]) - 12) <= 1,
                "pose used carrot distance instead of full endpoint distance");
    });
    run("directed turn and swing schedule actual 270-degree movement", [&] {
        reset();
        stalled = true;
        scheduled.turnToHeading(-90, 30, {.direction = AngularDirection::CW_CLOCKWISE}, false);
        stopped(scheduled);
        require(trace.size() > 1 && std::abs(turnPower(trace[1]) - 54) <= 1,
                "turn anchored shortest 90 degrees instead of directed 270 degrees");
        reset();
        stalled = true;
        scheduled.swingToPoint(-12, 0, DriveSide::LEFT, 30,
                               {.direction = AngularDirection::CW_CLOCKWISE}, false);
        stopped(scheduled);
        require(trace.size() > 1 && trace[1].l == 0 && std::abs(trace[1].r + 54) <= 1,
                "swing did not anchor directed turn magnitude");
    });
    run("locked schedule separates prealign, heading hold and re-alignment", [&] {
        reset(0, 0, 90);
        stalled = true;
        when = 10;
        event = [&] {
            state.h = 0;
            when = 20;
            event = [&] {
                state.h = 8 * M_PI / 180;
                when = 30;
                event = [&] {
                    state.h = 20 * M_PI / 180;
                    state.y = 14;
                    when = 40;
                    event = [&] { state.h = 0; };
                };
            };
        };
        scheduled.moveDistance(20, 0, 80, {}, false);
        stopped(scheduled);
        require(trace.size() > 5, "locked test did not take all scheduled steps");
        require(std::abs(turnPower(trace[1]) + 90) <= 1 && forwardPower(trace[1]) == 0,
                "prealign did not use 90-degree anchor");
        require(std::abs(forwardPower(trace[2]) - 40) <= 1, "initial linear leg distance not anchored");
        require(std::abs(turnPower(trace[3]) + 2) <= 1,
                "heading hold retained prealign turn gains instead of zero-heading anchor");
        require(std::abs(turnPower(trace[4]) + 20) <= 1 && forwardPower(trace[4]) == 0,
                "recovery did not use new 20-degree pivot anchor");
        require(std::abs(forwardPower(trace[5]) - 12) <= 1,
                "recovery replaced full leg distance anchor with remaining six inches");
    });
    run("locked pose independently schedules final pivot", [&] {
        reset();
        stalled = true;
        when = 10;
        event = [&] { state.y = 20; };
        scheduled.moveToPose(0, 20, 90, 100, {.headingLock = true}, false);
        stopped(scheduled);
        bool finalTurn = false;
        for (const auto& frame : trace) {
            if (frame.y == 20 && forwardPower(frame) == 0 && std::abs(turnPower(frame) - 90) <= 1)
                finalTurn = true;
        }
        require(finalTurn, "terminal pose did not select new 90-degree pivot gains");
    });
}
