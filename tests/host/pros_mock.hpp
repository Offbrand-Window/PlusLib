// Narrow host substitutes for V5 I/O. Production chassis/controllers are compiled unchanged.
#pragma once
#include <algorithm>
#include <array>
#include <cassert>
#include <atomic>
#include <mutex>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#ifdef __APPLE__
#define isnanf(x) std::isnan(x)
#endif
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 8192
#define TIMEOUT_MAX UINT32_MAX
namespace sim {
void drive(bool right, double command);
void tick(unsigned ms);
extern unsigned now;
#ifdef PLUSLIB_THREADED_SCHEDULER
extern std::atomic<unsigned char> mode;
void launchWorker(std::function<void()> fn);
#else
extern unsigned char mode;
#endif
inline std::vector<std::function<void()>> jobs;
}
namespace pros {
inline unsigned millis() { return sim::now; }
inline void delay(unsigned ms) { sim::tick(ms); }
namespace competition {
inline std::uint8_t get_status() {return sim::mode;}
}
struct Task {
 template <class F> explicit Task(F fn) {sim::jobs.push_back(std::move(fn));}
 static unsigned notify_take(bool, unsigned){return 0;}
};
struct Mutex {
 void lock(){take();}
 void unlock(){give();}
#ifdef PLUSLIB_THREADED_SCHEDULER
 std::mutex m;
 bool take(unsigned = TIMEOUT_MAX) {m.lock();return true;}
 bool give() {m.unlock();return true;}
#else
 bool held = false;
 bool take(unsigned = TIMEOUT_MAX) {assert(!held && "nested motion admission"); held=true; return true;}
 bool give() {assert(held && "double motion release"); held=false; return true;}
#endif
};
using motor_brake_mode_e = int;
using MotorBrake = int;
enum {E_MOTOR_BRAKE_HOLD=2};
enum class ImuStatus {ready, error};
class Imu {public: double rotation=0; double get_rotation(){return rotation;} void reset(){} ImuStatus get_status(){return ImuStatus::ready;} bool is_calibrating(){return false;} double get_heading(){return 0;}};
enum {E_CONTROLLER_MASTER};
namespace c {
using task_t=void*;
inline bool failNextTask=false;
inline task_t task_create(void (*entry)(void*),void* arg,unsigned,unsigned,const char*) {
 if(failNextTask){failNextTask=false;return nullptr;}
#ifdef PLUSLIB_THREADED_SCHEDULER
 sim::launchWorker([=]{entry(arg);});
#else
 sim::jobs.emplace_back([=]{entry(arg);});
#endif
 return reinterpret_cast<task_t>(1);
}
inline void controller_rumble(int,const char*) {}
}
class MotorGroup {
 public: explicit MotorGroup(bool right):right(right){}
 void move(double amount){sim::drive(right,amount);}
 int mode=0;void set_brake_mode_all(int m){mode=m;}
 std::vector<int> get_brake_mode_all(){return {mode};} void brake(){move(0);}
 bool right;
};
class Rotation {};
namespace adi {class Encoder{};}
}
namespace lemlib {struct MockLog{template<class... T> void debug(T&&...){} template<class... T> void warn(T&&...){} template<class... T> void error(T&&...){};}; inline MockLog* infoSink(){static MockLog sink;return &sink;}}
// PROS/newlib supplies these names to upstream pursuit/calibration code.
#define COMPETITION_DISABLED 1
