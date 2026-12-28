{
    using namespace lemlib;
    auto straight = Trajectory::plan({{0, 0, 0}, {0, 36, 0}}, 12);
    auto corner = Trajectory::plan({{0, 0, 0}, {0, 34, 0}, {12, 46, 90}, {48, 46, 90}}, 12,
                                   {.speed = 42, .acceleration = 60, .braking = 45, .lateralAcceleration = 16});
    run("profile braking, curvature, wheel limits, endpoint speeds", [&] {
        reset();
        const auto& samples = corner.samples();
        require(!samples.empty() && samples.front().velocity == 0 && samples.back().velocity == 0, "missing stops");
        float peak = 0, approach = 0;
        for (size_t i = 1; i < samples.size(); ++i) {
            auto a = samples[i - 1], b = samples[i];
            const float dt = b.time - a.time;
            require(dt > 0 && b.velocity - a.velocity <= 60 * dt + .002 && a.velocity - b.velocity <= 45 * dt + .002,
                    "acceleration violation");
            require(std::abs(b.omega * b.velocity) < 16.01 && b.velocity + 6 * std::abs(b.omega) < 48.01,
                    "corner violation");
            if (b.y < 20) peak = std::max(peak, b.velocity);
            if (b.y < 33) approach = b.velocity;
        }
        require(peak > approach + 6, "did not brake ahead of corner");
        require(straight.sample(0.1f).y > 0 && straight.sample(10).y == 36, "bad interpolation");
        require(Trajectory::plan({{0, 0, 0}, {0, 0, 90}}, 12).duration() == 0, "accepted pivot");
        require(Trajectory::plan({{0, 0, 0}, {0, 1, 0}}, 12, {.braking = NAN}).duration() == 0,
                "accepted invalid limits");
        require(c.followTrajectory({}, 1000) == MotionResult::Invalid, "accepted empty profile");
        require(c.followTrajectory(straight, 1000, {.left = {.kV = NAN}}) == MotionResult::Invalid, "bad gains");
    });
    run("RAMSETE reaches straight and reverse poses within command cap", [&] {
        for (int sign : {1, -1}) {
            reset(0, 0, 0, 85);
            auto path = Trajectory::plan({{0, 0, 0}, {0, 36.f * sign, 0}}, 12, {.reverse = sign < 0});
            require(c.followTrajectory(path, 3500, {.maxCommand = 85}) == MotionResult::Reached, "straight failed");
            arrived(0, 36 * sign, 3500, 1);
        }
    });
    run("RAMSETE corner with actuator lag and CSV capture", [&] {
        reset(0, 0, 0, 120);
        lagS = .03;
        enableTelemetry();
        const char* name = std::getenv("PLUSLIB_TRACE");
        auto result = c.followTrajectory(corner, 6500, {.maxCommand = 120}, true);
        require(result == MotionResult::Running, "could not launch");
        auto* file = name ? std::fopen(name, "w") : std::tmpfile();
        require(file, "trace file");
        bool header = true;
        while (worker.joinable() || !jobs.empty()) {
            pump();
            writeTelemetry(file, 16, header);
            header = false;
        }
        require(std::ftell(file) > 1000 && !droppedTelemetry(), "bad CSV");
        std::fclose(file);
        enableTelemetry(false);
        std::cout << "corner finish " << state.x << "," << state.y << " heading " << state.h * 180 / M_PI << " time "
                  << now << " ms\n";
        require(c.lastMotionResult() == MotionResult::Reached, "curve did not settle");
        arrived(48, 46, 6500, 1);
        require(head(state, 90) < 3, "heading miss");
    });
    run("travel waits ignore field corrections and distinguish a timed out wait", [&] {
        reset();
        stalled = true;
        when = 100;
        event = [] { state.y += 4; };
        c.moveToPoint(0, 24, 1000, {}, true);
        require(!c.waitForTravel(3) && now >= 1000, "correction counted as travel");
        drained();
        require(c.lastMotionResult() == MotionResult::TimedOut, "timeout missing");
        reset();
        c.moveDistance(18, 0, 2200, {}, true);
        require(c.waitForTravel(4) && state.y >= 4 && c.isInMotion(), "real checkpoint missing");
        drained();
        reset();
        c.turnToHeading(90, 2000, {}, true);
        require(c.waitForTravel(30) && head(state, 0) >= 30, "angular checkpoint missing");
        drained();
    });
    run("Boomerang reports a lateral miss", [&] {
        reset(5, 0, 0);
        c.moveToPose(0, 0, 0, 2000, {}, false);
        require(c.lastMotionResult() == MotionResult::MissedPose, "sideways miss hidden");
    });
    run("stall guard, one retry, release, persistent stall and disable", [&] {
        reset();
        require(!c.setStallPolicy({.windowMs = 5}), "invalid guard");
        require(c.setStallPolicy({.windowMs = 180}), "guard");
        stalled = true;
        c.moveToPoint(0, 24, 2000, {}, false);
        require(c.lastMotionResult() == MotionResult::Stalled && now < 500, "blocked point");
        require(c.setStallPolicy({.windowMs = 180, .retryPauseMs = 120}), "retry policy");
        reset();
        stalled = true;
        when = 260;
        event = [] { stalled = false; };
        c.moveDistance(22, 0, 3000, {}, false);
        arrived(0, 22, 3000);
        reset();
        stalled = true;
        require(c.followTrajectory(straight, 4000) == MotionResult::Stalled && now < 1400, "persistent stall");
        reset();
        stalled = true;
        when = 610;
        event = [] { stalled = false; };
        require(c.followTrajectory(straight, 4000) == MotionResult::Reached, "trajectory did not recover");
        reset();
        stalled = true;
        when = 250;
        event = [] { mode = 1; };
        c.moveToPoint(0, 24, 2000, {}, false);
        require(c.lastMotionResult() == MotionResult::ModeChanged && now < 350, "retry after disable");
        reset();
        require(c.setStallPolicy({}), "disable guard");
    });
    run("trajectory cancellation and bounded telemetry", [&] {
        reset();
        enableTelemetry();
        c.followTrajectory(straight, 3000, {}, true);
        require(!c.setStallPolicy({.windowMs = 200}), "accepted mid-run change");
        c.cancelAllMotions();
        drained();
        require(c.lastMotionResult() == MotionResult::Canceled, "canceled job result");
        reset();
        stalled = true;
        c.moveToPoint(0, 25, 3000, {}, false);
        require(droppedTelemetry() > 0, "missing overflow counter");
        enableTelemetry(false);
        TelemetryFrame f {};
        int count = 0;
        while (readTelemetry(f)) ++count;
        require(count == 256 && f.result == MotionResult::TimedOut && f.left == 0 && f.right == 0, "bad tail");
    });

    if (const char* input = std::getenv("PLUSLIB_PROFILE")) {
        run("user-calibrated drivetrain simulation", [&] {
            reset();
            std::ifstream file(input);
            require(bool(file >> lagS >> gainL >> gainR >> trackWidth) && lagS >= 0 && lagS <= 0.25 && gainL > 0 &&
                        gainL <= 5 && gainR > 0 && gainR <= 5 && trackWidth > 0 && trackWidth < 100,
                    "invalid simulator profile");
            lemlib::Chassis calibrated({&l, &r, float(trackWidth), 3.25, 300, 12}, {8, 0, 8, 0, .5, 90, 1, 220, 7},
                                       {2.7, 0, 5, 0, 1, 90, 2, 220, 7}, {nullptr, nullptr, nullptr, nullptr, nullptr},
                                       nullptr, nullptr);
            auto profile =
                Trajectory::plan({{0, 0, 0}, {0, 34, 0}, {12, 46, 90}, {48, 46, 90}}, trackWidth,
                                 {.speed = 42, .acceleration = 60, .braking = 45, .lateralAcceleration = 16});
            const auto result = calibrated.followTrajectory(profile, 6500, {.maxCommand = 120});
            std::cout << "Calibrated simulation miss " << err(48, 46) << " in, heading error " << head(state, 90)
                      << " deg, time " << now << " ms, result " << int(result) << "\n";
            require(result == MotionResult::Reached, "calibrated corner outside tolerance");
        });
    }
}
