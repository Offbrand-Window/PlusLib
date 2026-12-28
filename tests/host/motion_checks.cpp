// Deterministic no-slip differential drive. Test-time only: never links into a V5 project.
#include "pros_mock.hpp"
#include "lemlib/distance.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/util.hpp"
#include <stdexcept>
#include <bit>
#include <exception>
#include <iostream>
#include <fstream>
#include <cstdlib>
#include <thread>
#include <condition_variable>

namespace sim {
unsigned now; unsigned char mode; lemlib::OdomTravel travel;
struct Frame {double x=0,y=0,h=0,l=0,r=0;}; // compass h in radians
Frame state; std::vector<Frame> trace; double cap; std::function<void()> event;
unsigned when; bool stalled=false;
double trackWidth=12,lagS=0, gainL=1, gainR=1, velL=0, velR=0;
void require(bool ok,const char* message){if(!ok) throw std::runtime_error(message);}
void reset(double x=0,double y=0,double deg=0,double maxPower=127){
 require(jobs.empty(),"previous async task leaked into next case");
 travel={};state={x,y,deg*M_PI/180};trace={state};now=0;mode=0;cap=maxPower;event={};stalled=false;trackWidth=12;lagS=0;gainL=gainR=1;velL=velR=0;
}
void drive(bool right,double power) {
 require(std::isfinite(power),"nonfinite motor request");
 require(std::abs(power)<=cap+1.0e-3,"motor command exceeds configured test cap");
 (right?state.r:state.l)=std::trunc(power);
}
// Run the actual production dispatcher on a native worker thread, but allow it
// to progress exactly one delay boundary at a time. This models a slow RTOS worker
// without races in the simulated pose/clock. Mutex between turns is the barrier.
std::thread worker; thread_local bool isWorker=false;
std::mutex sched;std::condition_variable cv;bool paused=false, resume=false, finished=false;
std::exception_ptr workerError;
void pump(){
  std::unique_lock lk(sched);
  if(!worker.joinable()){
    if(jobs.empty()) return;
    auto fn=std::move(jobs.front());jobs.erase(jobs.begin());finished=paused=resume=false;
    worker=std::thread([fn=std::move(fn)]{isWorker=true;
      try{fn();}catch(...){workerError=std::current_exception();}
      {std::lock_guard guard(sched);finished=true;}cv.notify_all();});
  }else if(paused){paused=false;resume=true;cv.notify_all();}
  cv.wait(lk,[]{return paused || finished;});
  if(finished){lk.unlock();worker.join();if(workerError){auto e=workerError;workerError={};std::rethrow_exception(e);}}
}
void tick(unsigned ms){
 if(!isWorker && (worker.joinable() || !jobs.empty())){pump();return;}
 require(ms<=20000 && now<60000,"runaway control loop");
 if(!stalled){
   const double dt=ms/1000.,ips=52./127.,a=lagS>0 ? 1.-std::exp(-dt/lagS) : 1.;
   velL+=a*(state.l*gainL*ips-velL);velR+=a*(state.r*gainR*ips-velR);
   const double v=(velL+velR)*.5,omega=(velL-velR)/trackWidth;
   travel.inches+=std::abs(v*dt);travel.forward+=v*dt;travel.turnDeg+=omega*dt*180/M_PI;
   state.x+=v*dt*std::sin(state.h+omega*dt*.5);state.y+=v*dt*std::cos(state.h+omega*dt*.5);state.h+=omega*dt;
 }
 now+=ms;trace.push_back(state);
 if(event && now>=when){auto fn=std::move(event);event={};fn();}
 if(isWorker){
   std::unique_lock lk(sched);paused=true;cv.notify_all();cv.wait(lk,[]{return resume;});resume=false;
 }
}
void drained(){while(worker.joinable() || !jobs.empty()) pump();}
double err(double x,double y){return std::hypot(state.x-x,state.y-y);}
double head(const Frame& f,double target){return std::abs(std::remainder(f.h*180/M_PI-target,360.));}
double nearest(double x, double y){double best=1e20;for(auto f:trace)best=std::min(best,std::hypot(x-f.x,y-f.y));return best;}
void stopped(lemlib::Chassis& c){require(!c.isInMotion(),"motion still marked active");require(state.l==0 && state.r==0,"motors not stopped");}
void arrived(double x,double y,double deadline,double tol=1.7){require(err(x,y)<tol,"target miss");require(now<deadline,"motion ran until timeout");}
}

// Only external odometry/physical sensor hooks are faked. Chassis::getPose, motion
// dispatch, control code, exit windows and timer are the actual implementations.
namespace lemlib {
OdomTravel getOdomTravel(){return sim::travel;}
WallStats getWallStats(){return {};}
Pose getPose(bool radians){return {float(sim::state.x),float(sim::state.y),float(radians?sim::state.h:sim::state.h*180/M_PI)};}
void setPose(Pose p,bool radians){sim::state.x=p.x;sim::state.y=p.y;sim::state.h=radians?p.theta:degToRad(p.theta);}
void setSensors(OdomSensors, Drivetrain){} void init(){}
TrackingWheel::TrackingWheel(pros::MotorGroup* m,float d,float o,float r):diameter(d),distance(o),rpm(r),motors(m){}
void TrackingWheel::reset(){}
}

int main(){
 using namespace sim;
 pros::MotorGroup l(false),r(true);
 lemlib::Chassis c({&l,&r,12,3.25,300,12},{8,0,8,0,.5,90,1,220,7},{2.7,0,5,0,1,90,2,220,7},
                   {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
 size_t passed=0,failed=0;
 auto run=[&](const char* name,auto fn){try{fn();stopped(c);++passed;std::cout<<"PASS "<<name<<"\n";}
 catch(const std::exception& e){++failed;std::cerr<<"FAIL "<<name<<": "<<e.what()<<" (x="<<state.x<<" y="<<state.y<<" h="<<state.h*180/M_PI<<" t="<<now<<")\n";}};
 run("legacy point call",[&]{reset();c.moveToPoint(0,24,3000,{},false);arrived(0,24,3000);});
#ifndef PLUSLIB_BASELINE_ONLY
#include "locked_sweep.inc"
#include "natural_single.inc"
#include "waypoint_checks.inc"
#include "gain_motion_anchors.inc"
#include "path_schedule.inc"
 run("coordinate sweep and waypoint order",[&]{
   reset(0,0,0,82); c.moveToPath({{0,0},{0,18},{14,31},{33,32}},5500,{.maxSpeed=82},false);
   arrived(33,32,5500);require(nearest(0,18)<4 && nearest(14,31)<4,"missed intermediate points");
 });
 run("backward pursuit",[&]{
   reset(0,0,180,83);c.moveToPath({{0,20},{12,33}},5000,{.forwards=false,.maxSpeed=83},false);
   arrived(12,33,5000);require(std::any_of(trace.begin(),trace.end(),[](auto f){return f.l+f.r < -10;}),"not driven backwards");
 });
 run("locked point pivots before driving straight",[&]{
   reset(0,0,0,75);c.moveToPoint(22,0,5000,{.maxSpeed=75},false,true);arrived(22,0,5000);
   for(auto f:trace){require(std::abs(f.y)<1.25,"locked move took a curved route");
     if(f.x>2)require(head(f,90)<6,"lost locked heading during translation");}
 });
 run("signed inches nonzero starting pose",[&]{
   reset(4,10,90,70);c.moveDistance(-16,90,3500,{.maxSpeed=70},false,true);arrived(-12,10,3500);
   require(head(state,90)<2,"reversed robot instead of distance sign");
 });
 run("pose path follows intermediate tangent and final heading",[&]{
   reset(0,0,0,90);c.moveToPosePath({{0,14,0},{16,33,90},{34,33,90}},6500,{.maxSpeed=90},false);
   arrived(34,33,6500);require(head(state,90)<4,"wrong final orientation");double near=1e10;Frame mark;
   for(auto f:trace){double d=std::hypot(f.x-16,f.y-33);if(d<near){near=d;mark=f;}}
   require(near<4 && head(mark,90)<30,"intermediate pose tangent not followed");
 });
 run("duplicate positions on point path",[&]{
   reset();c.moveToPath({{0,0},{0,0},{0,12},{0,12}},3500,{},false);arrived(0,12,3500);
 });
 run("same-position pose rotates without translation",[&]{
   reset();c.moveToPosePath({{0,0,90}},3000,{},false);require(head(state,90)<4 && err(0,0)<.5,"turn in place failed");
 });
 run("empty path and zero distance",[&]{
   reset();c.moveToPath({},1000,{},false);c.moveToPosePath({},1000,{},false);
   c.moveDistance(0,0,1000,{},false,true);require(err(0,0)<.01,"empty motion drove the robot");
 });
 run("one deadline for whole path",[&]{
   reset();stalled=true;c.moveToPosePath({{0,20,0},{15,25,90},{30,25,90}},150,{},false);
   require(now<=165,"timeout reapplied per waypoint");
 });
 run("cancelled path stops, later motion succeeds",[&]{
   reset();when=120;event=[&]{c.cancelAllMotions();};
   c.moveToPath({{0,80},{50,80}},5000,{},false);
   require(now<220 && state.y<12,"active path ignored cancellation");stopped(c);
   c.moveDistance(6,0,2000,{},false,true);require(now<2200,"subsequent motion failed");
 });
 run("cornering does not shortcut a self-crossing route",[&]{
   reset(0,0,45,95);c.moveToPath({{20,20},{0,20},{20,0},{0,0}},11000,{.maxSpeed=95,.lookahead=4},false);
   arrived(0,0,11000);size_t from=0;for(auto p:std::vector<lemlib::PathPoint>{{20,20},{0,20},{20,0}}){
     while(from<trace.size() && std::hypot(trace[from].x-p.x,trace[from].y-p.y)>5)++from;
     require(from<trace.size(),"crossing skipped ordered knot");}
 });
 run("headingLock in aggregate; reverse pose and pivot",[&]{
   reset(0,0,180,72);c.moveToPose(0,18,90,5800,{.forwards=false,.maxSpeed=72,.headingLock=true},false);
   arrived(0,18,5800);require(head(state,90)<4,"final heading not held");
   for(auto f:trace) require(std::abs(f.x)<1.1,"locked pose curved");
 });
 run("backward flag never double-negates signed distance",[&]{
   reset(4,8,90);c.moveDistance(-14,90,3800,{.forwards=false},false,true);arrived(-10,8,3800);
 });
 run("reverse pose spline retains physical body orientation",[&]{
   reset(0,0,180);c.moveToPosePath({{0,16,180},{12,30,270}},5500,{.forwards=false},false);
   arrived(12,30,5500);require(head(state,270)<4,"reverse final heading off");
 });
 run("locked waypoint route includes perpendicular legs",[&]{
   reset(0,0,0,80);c.moveToPath({{0,18},{14,18}},6500,{.maxSpeed=80,.headingLock=true},false);
   arrived(14,18,6500);require(nearest(0,18)<1.5,"locked path cut corner");
 });
 run("disabled-mode transition stops path",[&]{
   reset();when=130;event=[] {mode=1;};c.moveToPath({{0,60},{40,60}},4000,{},false);
   require(now<250,"did not stop on competition change");
 });
 run("malformed routes rejected",[&]{
   reset();const float nan=std::numeric_limits<float>::quiet_NaN();
   c.moveToPath({{0,10},{nan,16}},500,{},false);c.moveToPosePath({{3,0,nan}},500,{},false);
   c.moveDistance(nan,0,500,{},false,true);require(err(0,0)<.005,"invalid route commanded motors");
 });
 run("locked asset route uses velocity samples and protects endpoint",[&]{
   reset(0,0,0,55);
   char rows[]="0, 0, 55\n0, 12, 45\n12, 12, 0\nendData";
   const asset path{reinterpret_cast<std::uint8_t*>(rows),sizeof(rows)-1};
   c.follow(path,5,6500,true,false,true);arrived(12,12,6500);
   require(nearest(0,12)<1.15,"asset lock cut the corner");
   for(auto f:trace)require(std::min(std::abs(f.x),std::abs(f.y-12))<1.25,"asset lock left the two straight lines");
 });
 run("malformed legacy path rejects entire file without moving",[&]{
   for(auto bad:{"oops, 18, 60", "1, 2", "NaN, 18, 40", "3junk, 12, 15"}){
     reset();
     std::string rows=std::string("0, 0, 55\n0, 12, 45\n")+bad+"\nendData";
     const asset p{reinterpret_cast<std::uint8_t*>(rows.data()),rows.size()};
     c.follow(p,5,3000,true,false,true);
     require(err(0,0)<.001 && head(state,0)<.001,"asset parser executed partially valid path");
   }
 });
 run("already disabled rejects motion before translation",[&]{
   reset();mode=COMPETITION_DISABLED;
   c.moveDistance(24,90,2500,{},false);c.moveToPosePath({{14,26,0}},3300,{},false);
   require(err(0,0)<.001 && head(state,0)<.001,"motion reached motors when already disabled");
 });
 run("dispatcher handles worker-allocation failure",[&]{
   reset();pros::c::failNextTask=true;c.moveToPath({{0,24}},3300,{},false);
   require(state.x==0 && state.y==0 && jobs.empty(),"failed launch moved or queued work");
   c.moveDistance(8,0,2800,{},false,true);arrived(0,8,2800);
 });
 run("field speed cap changes trip time; repeated runs with mild bias",[&]{
   unsigned slower=0;
   for(float power : {50.f,105.f}){
     unsigned first=0;
     for(double bias : {0.0,0.0,-.015,.015}){
       reset(0,0,0,power);lagS=.04;gainL=1+bias;gainR=1-bias;
       c.moveDistance(48,0,6600,{.maxSpeed=power},false,true);arrived(0,48,6600);
       require(std::abs(state.x)<1.0,"excess drift for bounded wheel imbalance");
       if(first==0)first=now;else if(bias==0)require(now==first,"identical setup yielded different duration");
     }
     if(power==50)slower=first;else require(first+200<slower,"raising speed did not materially improve travel time");
   }
 });
 run("legacy turn aborts on competition mode switch",[&]{
   reset();when=120;event=[] {mode=1;};c.turnToHeading(130,2800,{},false);require(now<220,"turn ignored mode switch");
 });
 run("asynchronous temporary points outlive call",[&]{
   reset();c.moveToPath({{0,9},{0,27}},4500,{},true);
   require(state.y<1,"async call unexpectedly completed synchronously");drained();arrived(0,27,4500);
 });
 run("FIFO async relatives sampled at execution, blocking call waits",[&]{
   reset(0,0,0,85);c.moveDistance(8,0,2200,{.maxSpeed=85},true,true);
   c.moveDistance(8,0,2200,{.maxSpeed=85},true,true);
   c.moveDistance(-5,0,2200,{.maxSpeed=85},false,true);drained();
   require(nearest(0,16)<1.6 && err(0,11)<1.9,"FIFO order, execution origin or wait incorrect");
 });
 run("cancel running async motion and reuse dispatcher",[&]{
   reset();c.moveToPath({{0,60}},3500,{},true);
   c.cancelAllMotions();drained();require(err(0,0)<0.6,"cancelAll left queued work");
   c.moveToPath({{0,9}},2000,{},false);arrived(0,9,2200);
 });
#include "gain_checks.inc"
#include "autonomy.inc"
#endif
 std::cout<<passed<<" passed, "<<failed<<" failed\n";return failed?1:0;
}
