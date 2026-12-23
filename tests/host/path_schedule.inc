// Gain schedule integration uses the actual chassis public entry points. These
// assertions observe wheel commands (not just the endpoint) to detect a missing
// anchor, a wrong coordinate convention, or silently ignored interpolation mode.
{
  using lemlib::GainSchedule;
  using lemlib::GainScheduleMode;
  using lemlib::ControllerSettings;
  const auto firstDrive = [] {
    const auto it = std::find_if(trace.begin(), trace.end(), [](const Frame& f) {
      return std::abs(f.l) + std::abs(f.r) > 1;
    });
    require(it != trace.end(), "scheduled path never drove");
    return *it;
  };
  const GainSchedule motionGains({{0,1,0,0},{10,2,0,0},{20,3,0,0},{40,5,0,0}},
                                 GainScheduleMode::MotionSetpoint);
  const GainSchedule errorGains({{0,1,0,0},{10,2,0,0},{20,3,0,0},{40,5,0,0}},
                                GainScheduleMode::ErrorMagnitude);
  const GainSchedule turnGains({{0,1,0,0},{90,1,0,0},{180,.4f,0,0}},
                             GainScheduleMode::MotionSetpoint);
  const auto makeLateral = [](const GainSchedule& s) {
      return ControllerSettings(8,0,0,0,.5f,90,1,220,0,s);
  };
  const ControllerSettings angular(2.7f,0,5,0,1,90,2,220,0,turnGains);
  // Compare under a non-saturated initial command. Total chord length is 20,
  // while Euclidean distance to endpoint is only sqrt(200). A first command
  // of 60 verifies use of route length including the actual measured start.
  run("scheduled coordinate path anchors actual total arc length",[&] {
      lemlib::Chassis route({&l,&r,12,3.25,300,12},makeLateral(motionGains),angular,
                            {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
      reset(4,0,0,100);
      route.moveToPath({{4,10},{14,10}},8000,{.maxSpeed=100,.lookahead=4},false);
      stopped(route); arrived(14,10,8000);
      const auto f=firstDrive();
      require(f.l>=59 && f.l<=60 && f.r>=59 && f.r<=60,"path schedule did not use 20-inch measured arc length");
  });
  run("scheduled coordinate path uses measured turn phase magnitude",[&] {
      lemlib::Chassis route({&l,&r,12,3.25,300,12},makeLateral(motionGains),angular,
                            {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
      reset(0,0,180,100);
      route.moveToPath({{0,20}},8000,{.maxSpeed=100},false);
      stopped(route); arrived(0,20,8000);
      const auto f=firstDrive();
      require(std::abs(std::abs(f.l)-72)<=1 && std::abs(std::abs(f.r)-72)<=1 && f.l*f.r<0,
              "alignment schedule ignored initial 180-degree turn");
  });
  run("scheduled pose path uses spline arc length",[&] {
      lemlib::Chassis route({&l,&r,12,3.25,300,12},makeLateral(motionGains),angular,
                            {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
      reset(0,0,0,100);
      route.moveToPosePath({{0,12,0},{12,20,90}},8500,{.maxSpeed=100,.lookahead=4},false);
      stopped(route); arrived(12,20,8500);
      require(head(state,90)<4,"scheduled pose path missed final heading");
      const auto f=firstDrive();
      // The Hermite spline arc is >26.4 inches; with the interpolated gain above,
      // its commanded speed begins >87. A 23.32-inch endpoint chord would be <78.
      require(f.l>=85 && f.r>=85,"pose path did not schedule actual Hermite arc");
  });
  run("error-scheduled path changes gains as remaining distance shrinks",[&] {
      lemlib::Chassis fixed({&l,&r,12,3.25,300,12},makeLateral(motionGains),angular,
                            {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
      lemlib::Chassis varying({&l,&r,12,3.25,300,12},makeLateral(errorGains),angular,
                              {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
      reset(); fixed.moveToPath({{0,25}},9000,{},false); stopped(fixed); arrived(0,25,9000);
      const auto fixedDuration=now;
      reset(); varying.moveToPath({{0,25}},9000,{},false); stopped(varying); arrived(0,25,9000);
      require(now>fixedDuration+300,"error-magnitude schedule did not vary gains along route");
  });
}
