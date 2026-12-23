// Included by the native host harness. Tests execute real PID and Chassis code.
{
    using namespace lemlib;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const float big = std::numeric_limits<float>::max();
    auto close = [&](float a,float b,const char* label) {
        require(std::isfinite(a) && std::abs(a-b)<=.0001f*std::max(1.f,std::abs(b)),label);
    };
    auto sameGains = [&](PIDGains a,PIDGains b) {
        close(a.kP,b.kP,"wrong proportional gain");
        close(a.kI,b.kI,"wrong integral gain");
        close(a.kD,b.kD,"wrong derivative gain");
    };
    const GainSchedule pOnly({{0,1,0,0},{10,3,0,0}});
    const GainSchedule setpoint({{0,1,0,0},{10,3,0,0}}, GainScheduleMode::MotionSetpoint);
    const PIDGains fallback{17,19,23};
    run("gain interpolation knots, clamp, absolute magnitude and sorting",[&]{
        reset();
        const GainSchedule schedule({{20,4,6,8},{0,2,0,12},{10,3,4,10}});
        require(schedule.valid()&&!schedule.empty(),"valid unsorted table rejected");
        sameGains(schedule.gainsAt(0,fallback),{2,0,12});
        sameGains(schedule.gainsAt(10,fallback),{3,4,10});
        sameGains(schedule.gainsAt(20,fallback),{4,6,8});
        sameGains(schedule.gainsAt(-5,fallback),{2.5,2,11});
        sameGains(schedule.gainsAt(15,fallback),{3.5,5,9});
        sameGains(schedule.gainsAt(99,fallback),{4,6,8});
        sameGains(schedule.gainsAt(nan,fallback),fallback);
        sameGains(schedule.gainsAt(inf,fallback),fallback);
        const GainSchedule offset({{8,7,0,2},{20,9,0,3}});
        sameGains(offset.gainsAt(0,fallback),{7,0,2});
        const GainSchedule singleton({{23,4,5,6}});
        sameGains(singleton.gainsAt(-1,fallback),{4,5,6});
        sameGains(singleton.gainsAt(76,fallback),{4,5,6});
        std::vector<GainPoint> source={{0,1,2,3},{2,3,4,5}};
        const GainSchedule copied(source);
        source.front().kP=99;
        sameGains(copied.gainsAt(0,fallback),{1,2,3});
    });
    run("gain invalid tables rejected in full with fixed fallback",[&]{
        reset();
        const GainSchedule empty;
        require(empty.valid()&&empty.empty(),"default schedule is not valid and empty");
        sameGains(empty.gainsAt(10,fallback),fallback);
        const std::vector<std::vector<GainPoint>> malformed={
          {{0,2,0,0},{-1,3,0,0}},{{0,1,0,0},{0,1,0,0}},
          {{3,2,0,0},{0,7,1,0},{3,8,2,0}},{{0,1,0,0},{nan,3,2,1}},
          {{0,1,0,0},{inf,1,2,3}},{{0,1,0,0},{3,inf,1,1}},
          {{0,1,0,0},{3,1,nan,1}},{{0,1,0,0},{3,1,1,-inf}}
        };
        for(const auto& rows:malformed){
            const GainSchedule invalid(rows);
            require(!invalid.valid(),"malformed/duplicate row accepted");
            sameGains(invalid.gainsAt(10,fallback),fallback);
            PID pid(7,0,0,0,false,invalid);close(pid.update(3),21,"invalid schedule did not use base gains");
        }
        const GainSchedule invalidMode({{0,1,0,0}},static_cast<GainScheduleMode>(99));
        require(!invalidMode.valid(),"invalid mode accepted");
        sameGains(invalidMode.gainsAt(10,fallback),fallback);
        PID replace(5,2,3,0,false,pOnly);
        replace.update(9);
        replace.setGainSchedule({});
        PID original(5,2,3,0,false);
        for(float e:{2.f,1.f,-.5f})close(replace.update(e),original.update(e),"replacement by empty table preserved stale state");
    });
    run("unscheduled PID bit-exact against prior LemLib arithmetic",[&]{
        reset();
        for(const float windup:{0.f,3.1f,100.f})for(bool signFlip:{false,true}){
            const float kp=3.1415f,ki=.0321f,kd=5.17f;
            PID old(kp,ki,kd,windup,signFlip);
            PID empty(kp,ki,kd,windup,signFlip,GainSchedule{});
            PID invalid(kp,ki,kd,windup,signFlip,GainSchedule({{0,1,0,0},{0,4,7,1}}));
            float integral=0,prev=0;
            uint32_t seed=2031983757;
            for(unsigned i=0;i<500;++i){
                if(i%57==0){integral=prev=0;old.reset();empty.reset(34);invalid.reset(-6);}
                seed=1664525u*seed+1013904223u;
                const float error=i%17==0?0.f:float(int(seed%2049)-1024)/73.f;
                integral += error;
                if(sgn(error)!=sgn(prev)&&signFlip)integral=0;
                if(std::fabs(error)>windup&&windup!=0)integral=0;
                const float derivative=error-prev;
                prev=error;
                const float reference=error*kp+integral*ki+derivative*kd;
                uint32_t ref=std::bit_cast<uint32_t>(reference);
                require(std::bit_cast<uint32_t>(old.update(error))==ref,"legacy PID output bit mismatch");
                require(std::bit_cast<uint32_t>(empty.update(error))==ref,"empty schedule changed legacy PID");
                require(std::bit_cast<uint32_t>(invalid.update(error))==ref,"invalid schedule changed legacy PID");
            }
        }
    });
    run("error-magnitude schedule follows signed live error; explicit anchor ignored",[&]{
        reset();PID pid(88,88,88,0,false,pOnly);
        require(pid.getGainSchedule().mode()==GainScheduleMode::ErrorMagnitude,"unexpected default schedule mode");
        pid.reset(10);close(pid.update(10),30,"high gain knot");
        close(pid.update(5),10,"interpolated live gain");
        close(pid.update(-5),-10,"reverse sign lost");
        pid.setMotionSetpoint(0);close(pid.update(-15),-45,"error mode used fixed motion anchor");
        close(pid.update(0),0,"zero error P output");
    });
    run("motion-setpoint schedule anchors and resets per move",[&]{
        reset();PID pid(88,0,0,0,false,setpoint);
        pid.reset(-10);close(pid.update(5),15,"reset did not anchor absolute distance");
        close(pid.update(-2),-6,"motion gains changed with error");
        pid.setMotionSetpoint(0);close(pid.update(2),2,"explicit new anchor ignored");
        pid.reset();close(pid.update(-5),-10,"first error did not latch");
        close(pid.update(.5),1,"first error latch changed halfway");
        pid.reset(inf);close(pid.update(nan),0,"NaN error drove PID");
        close(pid.update(2),2.8f,"nonfinite anchor was not cleared");
        close(pid.update(.25f),.35f,"lazy latch changed");
        pid.setMotionSetpoint(nan);close(pid.update(-10),-30,"nonfinite setpoint did not reopen anchor");
        close(pid.update(2),6,"new anchor not retained");
    });
    run("scheduled integral weight is historical; no rescaling on gain change",[&]{
        reset();PID pid(0,0,0,0,false,GainSchedule({{0,0,0,0},{10,0,2,0}}));
        close(pid.update(5),5,"midpoint integral wrong");
        close(pid.update(10),25,"historical integral was rescaled");
        close(pid.update(0),25,"existing integral contribution discarded at zero Ki");
        close(pid.update(-5),20,"signed integral contribution wrong");
        pid.reset();close(pid.update(0),0,"reset retained weighted integral");
        PID windup(0,0,0,8,true,GainSchedule({{0,0,1,0},{10,0,2,0}}));
        close(windup.update(5),7.5,"initial weighted integral");
        close(windup.update(10),0,"windup threshold ignored");
        close(windup.update(5),7.5,"windup reset failed");
        close(windup.update(-5),0,"sign-flip integral not cleared");
        close(windup.update(-5),-7.5,"negative integral not accumulated");
        windup.setGainSchedule(GainSchedule({{0,0,2,0}}));
        close(windup.update(-5),0,"schedule replacement did not reset controller state");
        close(windup.update(-5),-10,"new integral gain inactive");
    });
    run("scheduled derivative and explicit re-anchor do not mutate previous error",[&]{
        reset();PID pid(0,0,0,0,false,GainSchedule({{0,0,0,2},{10,0,0,4}},GainScheduleMode::MotionSetpoint));
        pid.reset(0);
        close(pid.update(5),10,"first derivative term not compatible");
        pid.setMotionSetpoint(10);close(pid.update(5),0,"D spike on gain transition");
        close(pid.update(3),-8,"signed derivative under changed gain wrong");
        close(pid.update(nan),0,"NaN error nonzero output");
        close(pid.update(2),-4,"nonfinite error corrupted derivative state");
        pid.setGainSchedule(pOnly);close(pid.update(2),2.8f,"replacement schedule did not activate");
    });
    run("extreme finite gains and invalid scheduled errors cannot produce nonfinite output",[&]{
        reset();
        const GainSchedule huge({{0,-big,0,0},{10,big,0,0}});
        const auto mid=huge.gainsAt(5,fallback);
        require(std::isfinite(mid.kP)&&std::abs(mid.kP)<big*.001f,"finite opposite-gain interpolation overflow");
        PID pid(0,0,0,0,false,GainSchedule({{0,1,1,1},{10,big,big,big}}));
        close(pid.update(big),0,"overflowing PID response not suppressed");
        close(pid.update(inf),0,"nonfinite error not suppressed");
        // A bad update must not poison I/D; compare against an untouched controller.
        PID untouched(0,0,0,0,false,GainSchedule({{0,1,1,1},{10,big,big,big}}));
        close(pid.update(1e-9f),untouched.update(1e-9f),"overflow corrupted PID state");
        PID first(0,0,0,0,false,GainSchedule({{1,1,0,0},{10,big,0,0}},GainScheduleMode::MotionSetpoint));
        close(first.update(big),0,"overflowing fixed-mode first update not suppressed");
        close(first.update(1),1,"failed first update incorrectly latched a huge anchor");
        close(first.update(2),2,"successful first update did not latch");
    });

    run("base motion traces identical with missing, empty or invalid schedules",[&]{
        reset();
        using Action=std::function<void()>;
        const std::vector<Action> moves={
            [&]{c.moveToPoint(0,20,4000,{},false);},
            [&]{c.moveToPose(0,24,0,4000,{},false);},
            [&]{c.turnToHeading(90,3500,{},false);},
            [&]{c.swingToHeading(-70,DriveSide::LEFT,4000,{},false);},
            [&]{c.moveDistance(-14,0,4000,{},false,true);},
            [&]{c.moveToPath({{0,16},{10,23}},4500,{},false);},
            [&]{c.moveToPosePath({{0,16,0},{13,29,90}},5500,{},false);}
        };
        const GainSchedule invalid({{0,0,0,0},{0,4,0,0}});
        for(const auto& motion:moves){
            c.lateralPID.setGainSchedule({});c.angularPID.setGainSchedule({});
            reset();motion();const auto baseline=trace;const auto elapsed=now;
            c.lateralPID.setGainSchedule(invalid);c.angularPID.setGainSchedule(invalid);
            reset();motion();
            require(now==elapsed&&trace.size()==baseline.size(),"invalid schedule changed fixed motion duration");
            for(size_t i=0;i<trace.size();++i){
                const auto a=trace[i],b=baseline[i];
                require(a.x==b.x&&a.y==b.y&&a.h==b.h&&a.l==b.l&&a.r==b.r,
                        "invalid schedule changed a fixed motion motor/pose trace");
            }
        }
        c.lateralPID.setGainSchedule({});c.angularPID.setGainSchedule({});
    });
    for(const auto scheduleMode:{GainScheduleMode::ErrorMagnitude,GainScheduleMode::MotionSetpoint}){
        const auto modeName=scheduleMode==GainScheduleMode::ErrorMagnitude?"live":"setpoint";
        const GainSchedule linear({{0,5.5,0,7},{12,6.5,0,7.5},{48,8,0,8}},scheduleMode);
        const GainSchedule angular({{0,2.5,0,5},{60,2.7,0,5},{180,3,0,5}},scheduleMode);
        // Zero base gains: any omitted constructor or motion schedule integration cannot pass.
        lemlib::Chassis scheduled({&l,&r,12,3.25,300,12},
            {0,0,0,0,.5,90,1,220,7,linear},{0,0,0,0,1,90,2,220,7,angular},
            {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
        const auto name=[&](const char* suffix){return std::string(modeName)+" "+suffix;};
        run(name("gain schedule actual point/pose and signed locked distance").c_str(),[&]{
            reset(0,0,0,85);scheduled.moveToPoint(0,22,4500,{.maxSpeed=85},false);arrived(0,22,4500);stopped(scheduled);
            reset(0,0,0,85);scheduled.moveToPose(0,22,0,4500,{.maxSpeed=85},false);arrived(0,22,4500);stopped(scheduled);
            reset(4,6,90,85);scheduled.moveDistance(-16,90,4500,{.maxSpeed=85},false,true);
            arrived(-12,6,4500);require(head(state,90)<3,"scheduled reverse heading drift");stopped(scheduled);
            reset(0,0,0,75);scheduled.moveToPose(22,0,180,6500,{.maxSpeed=75,.headingLock=true},false);
            arrived(22,0,6500);require(head(state,180)<4,"scheduled final pivot missed heading");stopped(scheduled);
        });
        run(name("gain schedule turns and swings in both directions").c_str(),[&]{
            reset(0,0,0,85);scheduled.turnToHeading(90,4000,{.maxSpeed=85},false);
            require(head(state,90)<3&&err(0,0)<.001&&now<4000,"scheduled turnToHeading failed");stopped(scheduled);
            reset(0,0,0,85);scheduled.turnToPoint(-20,0,4000,{.maxSpeed=85},false);
            require(head(state,-90)<3&&err(0,0)<.001&&now<4000,"scheduled turnToPoint failed");stopped(scheduled);
            reset(0,0,0,85);scheduled.swingToHeading(-75,DriveSide::LEFT,5000,{.maxSpeed=85},false);
            require(head(state,-75)<3&&now<5000,"scheduled swingToHeading failed");stopped(scheduled);
            reset(0,0,0,85);scheduled.swingToPoint(30,15,DriveSide::RIGHT,5000,{.maxSpeed=85},false);
            require(head(state,std::atan2(30-state.x,15-state.y)*180/M_PI)<4&&now<5000,"scheduled swingToPoint failed");stopped(scheduled);
        });
        run(name("scheduled repeatability, speed cap and cancellation/restart").c_str(),[&]{
            unsigned elapsed=0;
            std::vector<Frame> reference;
            for(int i=0;i<4;++i){
                reset(2,-4,30,78);lagS=.04;gainL=1.015;gainR=.985;
                scheduled.moveDistance(24,30,5000,{.maxSpeed=78},false,true);stopped(scheduled);
                arrived(14,-4+24*std::cos(30*M_PI/180),5000,1.8);
                if(!i){elapsed=now;reference=trace;}else{
                    require(now==elapsed&&trace.size()==reference.size(),"identical scheduled run changed duration");
                    for(size_t j=0;j<trace.size();++j){
                        const auto a=trace[j],b=reference[j];
                        require(a.x==b.x&&a.y==b.y&&a.h==b.h&&a.l==b.l&&a.r==b.r,"repeat scheduled trace diverged");
                    }
                }
            }
            reset();when=120;event=[&]{scheduled.cancelAllMotions();};
            scheduled.moveDistance(80,0,5000,{},false,true);
            require(now<220&&state.y<10,"scheduled motion ignored cancel");stopped(scheduled);
            reset();when=130;event=[] {mode=COMPETITION_DISABLED;};
            scheduled.turnToHeading(150,4000,{},false);
            require(now<250,"scheduled turn ignored disable");stopped(scheduled);
            reset();mode=COMPETITION_DISABLED;
            scheduled.moveToPoint(0,20,4000,{},false);require(err(0,0)<.001,"disabled scheduled motion drove drivetrain");stopped(scheduled);
            reset();scheduled.moveDistance(12,0,3500,{},true,true);scheduled.moveDistance(-5,0,3500,{},false,true);drained();
            arrived(0,7,7000,1.8);stopped(scheduled);
        });
    }
}
