// Included from motion_checks.cpp. All coordinates here are inches.
// The sweep has no slip, latency, battery sag or drivetrain imbalance; numbers
// below describe only this plant. Never report this as real-robot accuracy.
run("48 signed-distance cases: compass, wrap, reverse, caps, straightness", [&] {
    unsigned cases = 0, maxTime = 0;
    double maxEndpoint = 0, maxCross = 0;
    for (const double heading : {-175., -55., 0., 43., 90., 358.}) {
        const double h = heading * M_PI / 180.;
        for (const float inches : {-36.f, -8.f, 8.f, 36.f}) {
            for (const int maxPower : {48, 110}) {
                const double sx = 5.25, sy = -8.75;
                reset(sx, sy, heading + ((cases % 3 == 0) ? 110. : -33.), maxPower);
                c.moveDistance(inches, static_cast<float>(heading), 6500,
                               {.maxSpeed = static_cast<float>(maxPower)}, false);
                const double tx = sx + std::sin(h) * inches, ty = sy + std::cos(h) * inches;
                arrived(tx, ty, 6500, 1.25); stopped(c);
                maxEndpoint = std::max(maxEndpoint, err(tx, ty));
                maxTime = std::max(maxTime, now);
                for (const auto& f : trace) {
                    const double lateral = std::abs((f.x - sx) * std::cos(h) - (f.y - sy) * std::sin(h));
                    maxCross = std::max(maxCross, lateral);
                    require(lateral < 1.0, "excess ideal-model lateral wander");
                    if (std::abs(f.l + f.r) > 2) require(head(f, heading) < 6, "translated before alignment");
                }
                ++cases;
            }
        }
    }
    std::cout << "  " << cases << " ideal-model moves; worst endpoint " << maxEndpoint
              << " in, worst transverse error " << maxCross << " in, longest " << maxTime << " ms.\n";
});
run("sideways shove: projected distance alone must not settle", [&] {
    reset(0,0,0,70);
    when=140; event=[] { state.x += 5; };
    c.moveDistance(22,0,2500,{.maxSpeed=70},false,true);
    require(now >= 2500 && now <= 2530, "declared arrival despite five inches of cross-track error");
    require(std::abs(state.x - 5) < .1, "turned off the locked heading to chase the target");
    require(head(state,0) < .1, "fixed heading changed after sideways translation");
});
run("locked pose: translation precedes final heading", [&] {
    reset(0,0,125,80);
    c.moveToPose(0,20,90,6000,{.maxSpeed=80,.headingLock=true},false);
    arrived(0,20,6000,1.3);
    require(head(state,90) < 3, "failed to face final pose heading");
    for(const auto& f : trace) require(std::abs(f.x) < 1, "curved into final pose");
});
run("reverse flag doesn't double-negate a negative distance", [&] {
    reset(0,0,180);
    c.moveDistance(-12,180,3500,{.forwards=false},false);
    arrived(0,12,3500);
});
