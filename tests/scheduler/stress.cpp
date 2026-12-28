// Production Chassis and dispatch.cpp under actual OS threads. No robot/SDK required.
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/distance.hpp"
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace sim {
unsigned now = 0; // actual time is irrelevant to scheduler polling
std::atomic<unsigned char> mode{0};
std::mutex workersGuard;
std::vector<std::thread> workers;
thread_local std::atomic<bool>* enteredDelay = nullptr;
void require(bool ok, const char* message) {
    if (!ok) { std::fprintf(stderr, "FAIL: %s\n", message); std::abort(); }
}
void drive(bool, double power) { require(power == 0, "scheduler sent a nonzero motor command"); }
void launchWorker(std::function<void()> fn) {
    std::lock_guard lock(workersGuard);
    workers.emplace_back(std::move(fn));
}
void tick(unsigned ms) {
    // In the actual dispatcher the first delay occurs only after the job was
    // queued or a wait target was captured. This is our ordering handshake.
    if (enteredDelay) enteredDelay->store(true);
    std::this_thread::sleep_for(std::chrono::microseconds(25*ms));
}
void waitFlag(const std::atomic<bool>& f) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (!f.load()) {
        require(std::chrono::steady_clock::now() < until, "thread did not reach expected barrier");
        std::this_thread::yield();
    }
}
void joinWorkers() {
    std::vector<std::thread> copy;
    { std::lock_guard lock(workersGuard); copy.swap(workers); }
    for (auto& w : copy) w.join();
}
}
namespace lemlib {
OdomTravel getOdomTravel(){return {};}
WallStats getWallStats(){return {};}
Pose getPose(bool) { return {0,0,0}; }
void setPose(Pose, bool) {}
void setSensors(OdomSensors, Drivetrain) {}
void init() {}
TrackingWheel::TrackingWheel(pros::MotorGroup* m,float d,float o,float r):diameter(d),distance(o),rpm(r),motors(m){}
void TrackingWheel::reset() {}
}
struct Harness : lemlib::Chassis { using Chassis::Chassis; using Chassis::dispatchMotion; };

enum class Outcome { drain, dropAll, cancelFirst, modeChange };
void exercise(Harness& c, Outcome outcome) {
    using namespace sim;
    constexpr int n = 8;
    std::atomic<bool> firstStarted{false}, release{false}, firstDone{false};
    std::atomic<int> inside{0}, completed{0};
    std::vector<int> order; // written only by the scheduler worker
    c.dispatchMotion(true,[&] {
        require(inside.fetch_add(1)==0,"two concurrent motor owners");
        firstStarted=true;
        while (!release && c.isInMotion() && mode==0) std::this_thread::yield();
        // Exercise the cleanup window while queued callers are already released.
        std::this_thread::sleep_for(std::chrono::microseconds(350));
        firstDone=true;
        require(inside.fetch_sub(1)==1,"first ownership lost");
    });
    waitFlag(firstStarted);
    std::array<std::atomic<bool>, n> admitted{};
    std::vector<std::thread> callers;
    for (int k=0;k<n;++k) {
        callers.emplace_back([&,k] {
            enteredDelay = &admitted[k];
            c.dispatchMotion((k%2)==0,[&,k]{
                require(inside.fetch_add(1)==0,"concurrent bodies");
                order.push_back(k);
                std::this_thread::sleep_for(std::chrono::microseconds(20));
                ++completed;
                require(inside.fetch_sub(1)==1,"queued ownership lost");
            });
            enteredDelay=nullptr;
        });
        waitFlag(admitted[k]); // guarantees FIFO arrival without assuming a sleep duration
    }
    std::atomic<bool> waitStarted[3]{}, waited[3]{};
    std::vector<std::thread> observers;
    for(int i=0;i<3;++i) {
        observers.emplace_back([&,i]{
            enteredDelay=&waitStarted[i]; c.waitUntilDone(); enteredDelay=nullptr;
            require(firstDone,"waitUntilDone returned while initial body was running");
            if(outcome==Outcome::drain || outcome==Outcome::cancelFirst)
                require(completed==n,"waitUntilDone returned in a handoff gap");
            waited[i]=true;
        });
        waitFlag(waitStarted[i]);
    }
    if (outcome==Outcome::drain) release=true;
    else if (outcome==Outcome::dropAll) c.cancelAllMotions();
    else if (outcome==Outcome::cancelFirst) c.cancelMotion();
    else mode=1; // all queued jobs captured the original enabled mode
    for (auto& t: callers) t.join();
    for (auto& t: observers) t.join();
    joinWorkers();
    for (auto& f: waited) require(f,"waiter left behind");
    require(!c.isInMotion() && !inside,"scheduler remained active");
    if(outcome==Outcome::drain || outcome==Outcome::cancelFirst) {
        require(order.size()==n,"queued job lost");
        for(int k=0;k<n;++k) require(order[k]==k,"FIFO order violated");
    } else require(order.empty(),"a discarded or disabled job executed");
    mode=0;
    std::atomic<bool> reused{false};
    c.dispatchMotion(false,[&]{reused=true;}); joinWorkers();
    require(reused,"scheduler could not be reused");
}
int main() {
    pros::MotorGroup l(false),r(true);
    Harness c({&l,&r,12,3.25,300,12},{8,0,8,0,.5,90,1,220,7},{2.7,0,5,0,1,90,2,220,7},
              {nullptr,nullptr,nullptr,nullptr,nullptr},nullptr,nullptr);
    for(int i=0;i<24;++i)
        for(auto result:{Outcome::drain,Outcome::dropAll,Outcome::cancelFirst,Outcome::modeChange}) exercise(c,result);
    bool invoked=false;
    pros::c::failNextTask=true; c.dispatchMotion(false,[&]{invoked=true;}); c.waitUntilDone();
    sim::require(!invoked && !c.isInMotion(),"task-create failure stranded a job");
    c.dispatchMotion(false,[&]{invoked=true;}); sim::joinWorkers();
    sim::require(invoked,"failed creation poisoned scheduler");
    std::puts("PASS: 96 threaded queue rounds; 768 queued callers, 288 waiters; FIFO, cancellation, mode changes, worker failure and reuse.");
}
