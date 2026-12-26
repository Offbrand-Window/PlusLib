// Test the real public moveToPose function rather than the heading helper alone.
run("standalone natural agrees with an explicit arrival heading", [&] {
    for (const bool reverse : {false, true}) {
        for (const bool locked : {false, true}) {
            const float expected = reverse ? -90.f : 90.f; // from (3,-4) to (27,-4)
            const lemlib::MoveToPoseParams opts{.forwards = !reverse, .maxSpeed = 74, .headingLock = locked};
            reset(3, -4, expected - 15, 74);
            c.moveToPose(27, -4, expected, 6500, opts, false);
            arrived(27, -4, 6500);
            const auto explicitTrace = trace;
            reset(3, -4, expected - 15, 74);
            c.moveToPose(27, -4, lemlib::pose::natural, 6500, opts, false);
            arrived(27, -4, 6500);
            require(head(state, expected) < 4, "wrong natural body heading");
            require(trace.size() == explicitTrace.size(), "natural changed controller timing");
            for (std::size_t i = 0; i < trace.size(); ++i)
                require(trace[i].l == explicitTrace[i].l && trace[i].r == explicitTrace[i].r,
                        "natural did not use the explicit-heading controller");
        }
    }
});
run("standalone natural resolves only when the queued motion starts", [&] {
    reset(0, 0, 0, 76);
    c.moveDistance(20, 0, 3500, {.maxSpeed = 76}, true, true);
    c.moveToPose(24, 20, lemlib::pose::natural, 6500, {.maxSpeed = 76, .headingLock = true}, false);
    arrived(24, 20, 10000);
    require(head(state, 90) < 5, "resolved from submission position rather than end of first move");
});
run("coincident natural pose holds heading; malformed headings do not move", [&] {
    for (const bool locked : {false, true}) {
        reset(5, -2, -119);
        c.moveToPose(5, -2, lemlib::pose::natural, 3000,
                     {.forwards = false, .minSpeed = 16, .headingLock = locked}, false);
        c.moveToPose(23, 6, std::numeric_limits<float>::quiet_NaN(), 3000, {}, false, locked);
        c.moveToPose(23, 6, -std::numeric_limits<float>::infinity(), 3000, {}, false, locked);
        require(head(state, -119) < 1e-4 && err(5, -2) < 1e-4, "unexpected motion");
        require(now < 100, "degenerate or malformed heading consumed timeout");
    }
});
