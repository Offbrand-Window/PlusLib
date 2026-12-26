// Drive actual public APIs against the same odometry and deterministic V5 plant
// as the legacy motion suite. No physical positioning claims are made here.
{
 const auto natural=lemlib::pose::natural;
 const auto sameTrace=[&](const std::vector<Frame>& a,const char* msg){
   require(a.size()==trace.size(),msg);
   for(size_t i=0;i<a.size();++i)
     require(a[i].l==trace[i].l && a[i].r==trace[i].r,msg);
 };
 for(bool posePath:{false,true}){
   run(posePath?"pose knots: destination speed cap, then inherit":"point knots: destination speed cap, then inherit",[&]{
     reset(0,0,0,96);
     if(posePath)c.moveToPosePath({{0,24,natural,{.maxSpeed=35}},{0,72,natural}},12500,{.maxSpeed=96},false);
     else c.moveToPath({{0,24,{.maxSpeed=35}},{0,72}},12500,{.maxSpeed=96},false);
     arrived(0,72,12500);
     bool sawFirst=false,sawSecond=false;
     for(auto f:trace){
       if(f.y>1 && f.y<22){sawFirst=true;require(std::max(std::abs(f.l),std::abs(f.r))<=35,"cap ignored on first leg");}
       if(f.y>29 && f.y<67 && f.l>45 && f.r>45)sawSecond=true;
     }
     require(sawFirst && sawSecond,"local cap leaked into next leg or leg was skipped");
   });
   run(posePath?"pose knots: validate all before moving":"point knots: validate all before moving",[&]{
     reset();
     if(posePath)c.moveToPosePath({{0,14,natural},{0,28,natural,{.lookahead=-1}}},5000,{},false);
     else c.moveToPath({{0,14},{0,28,{.lookahead=-1}}},5000,{},false);
     for(auto f:trace)require(f.l==0 && f.r==0,"invalid late override executed path prefix");
   });
   run(posePath?"pose knots: explicit false and zero override":"point knots: explicit false and zero override",[&]{
     auto approach=[&](bool expected){
       const lemlib::MoveToPathParams params=expected ? lemlib::MoveToPathParams{.forwards=false,.maxSpeed=80,.lookahead=4}
                   :lemlib::MoveToPathParams{.maxSpeed=80,.minSpeed=35,.earlyExitRange=7,.lookahead=4,.headingLock=true};
       const lemlib::PathParamsOverride o=expected ? lemlib::PathParamsOverride{} :
          lemlib::PathParamsOverride{.forwards=false,.minSpeed=0,.earlyExitRange=0,.headingLock=false};
       reset(0,0,180,80);
       if(posePath)c.moveToPosePath({{0,20,natural,o}},5500,params,false,!expected);
       else c.moveToPath({{0,20,o}},5500,params,false,!expected);
       arrived(0,20,5500);
     };
     approach(true);auto reference=trace;approach(false);sameTrace(reference,"explicit false/zero didn't override inherited options");
   });
   run(posePath?"pose knots: shared deadline and cancellation":"point knots: shared deadline and cancellation",[&]{
     for(bool cancel:{false,true}){
       reset();if(cancel){when=540;event=[&]{c.cancelAllMotions();};}
       if(posePath)c.moveToPosePath({{0,4,natural,{.maxSpeed=40}},{0,100,natural}},650,{},false);
       else c.moveToPath({{0,4,{.maxSpeed=40}},{0,100}},650,{},false);
       require(now<=(cancel?555u:665u),"per-waypoint motion exceeded shared cancel/deadline");
       require(state.y>0 && state.y<80,"cancel/deadline test did not traverse path prefix");
     }
   });
 }
 run("natural pose path chooses the angle bisector and terminal incoming bearing",[&]{
   const auto execute=[&](bool automatic,bool reverse){
     reset(0,0,reverse?180:0,90);
     const float s=reverse?180.f:0.f;
     c.moveToPosePath({{0,22,automatic?natural:s+45},{22,22,automatic?natural:s+90}},
                      10000,{.forwards=!reverse,.maxSpeed=90,.lookahead=4},false);
     arrived(22,22,10000); require(head(state,s+90)<4,"terminal natural bearing ignored");
   };
   for(bool reverse:{false,true}){
     execute(false,reverse);auto reference=trace;execute(true,reverse);
     sameTrace(reference,"natural incoming/outgoing bisector differs from explicit equivalent");
   }
 });
 run("legacy vector poses keep explicit headings",[&]{
   reset();std::vector<lemlib::Pose> legacy{{0,16,0},{14,30,90}};
   c.moveToPosePath(legacy,7000,{.maxSpeed=78},false);
   arrived(14,30,7000);auto reference=trace;
   reset();c.moveToPosePath({{0,16,0},{14,30,90}},7000,{.maxSpeed=78},false);
   sameTrace(reference,"legacy pose vectors and braced pose lists differ");
 });
 run("degenerate natural pose with no bearing holds orientation", [&]{
   reset(5,-3,319);c.moveToPosePath({{5,-3,natural},{5,-3,natural}},3000,{},false);
   require(head(state,319)<.005 && err(5,-3)<.005,"duplicate natural poses moved robot");
 });
 run("natural cusp arrives and turns without tracing a backward loop", [&]{
   reset();c.moveToPosePath({{0,26,natural},{0,5,natural}},10000,{.maxSpeed=84},false);
   arrived(0,5,10000);require(nearest(0,26)<1.7 && head(state,180)<4,"cusp skipped knot or wrong end bearing");
   for(auto f:trace)require(f.y<28 && std::abs(f.x)<1.6,"reversal drew a large loop");
 });
 for(bool posePath:{false,true}){
   run(posePath?"pose path changes drive direction at knot":"coordinate path changes drive direction at knot",[&]{
     reset();
     if(posePath)c.moveToPosePath({{0,28,natural},{0,5,natural,{.forwards=false}}},10000,{.maxSpeed=86},false);
     else c.moveToPath({{0,28},{0,5,{.forwards=false}}},10000,{.maxSpeed=86},false);
     arrived(0,5,10000);require(nearest(0,28)<1.7,"direction change skipped knot");
     require(head(state,0)<4 && std::any_of(trace.begin(),trace.end(),[](auto f){return f.l+f.r < -30;}),
             "reverse leg executed as forward travel");
   });
   run(posePath?"pose knots: explicit lookahead honored":"coordinate knots: explicit lookahead honored",[&]{
     for(bool explicitOverride:{true,false}){
       reset();auto leg=explicitOverride ? lemlib::PathParamsOverride{.lookahead=3} : lemlib::PathParamsOverride{};
       auto settings=lemlib::MoveToPathParams{.maxSpeed=79,.lookahead=explicitOverride?11.f:3.f};
       if(posePath)c.moveToPosePath({{0,14,natural,leg},{18,25,natural,leg},{27,40,natural,leg}},8500,settings,false);
       else c.moveToPath({{0,14,leg},{18,25,leg},{27,40,leg}},8500,settings,false);
       arrived(27,40,8500);
       static std::vector<Frame> reference;if(explicitOverride)reference=trace;else sameTrace(reference,"waypoint lookahead ignored");
     }
   });
 }
 for(bool posePath:{false,true}){
   run(posePath?"pose knots: large terminal range cannot skip prior knots":"point knots: large terminal range cannot skip prior knots",[&]{
     reset();const lemlib::PathParamsOverride early{.minSpeed=15,.earlyExitRange=100};
     if(posePath)c.moveToPosePath({{0,14,natural},{0,32,natural},{0,61,natural,early}},8500,{.maxSpeed=85},false);
     else c.moveToPath({{0,14},{0,32},{0,61,early}},8500,{.maxSpeed=85},false);
     require(state.y>30 && state.y<38 && now<8500,"terminal allowance applied outside its own leg");
   });
 }
 for(bool posePath:{false,true}){
   run(posePath?"pose knots: early departure does not return to skipped knot":"point knots: early departure does not return to skipped knot",[&]{
     reset();const lemlib::PathParamsOverride leaveEarly{.minSpeed=25,.earlyExitRange=10};
     if(posePath)c.moveToPosePath({{0,32,natural,leaveEarly},{0,4,natural,{.forwards=false}}},
                                  9500,{.maxSpeed=80},false);
     else c.moveToPath({{0,32,leaveEarly},{0,4,{.forwards=false}}},9500,{.maxSpeed=80},false);
     arrived(0,4,9500);
     double peak=0;for(auto f:trace)peak=std::max(peak,f.y);
     require(peak>=21 && peak<24,"robot revisited a knot it had already left early");
   });
 }
}
