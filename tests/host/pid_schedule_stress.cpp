// Standalone stress test; allocation hooks never affect the chassis test process.
#include "lemlib/pid.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <bit>
#include <new>
#include <cstdint>

static unsigned totalAllocations;
void* operator new(size_t n) {
   ++totalAllocations;
   if (auto p=std::malloc(n ? n : 1)) return p;
   throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }
void* operator new[](size_t n) { return ::operator new(n); }
void operator delete[](void* p) noexcept { ::operator delete(p); }
void operator delete[](void* p, size_t) noexcept { ::operator delete(p); }

using namespace lemlib;
int main(){
  std::vector<GainPoint> knots;
  for (int i=8191;i>=0;--i) knots.push_back({float(i)*.25f, float(i)*2, -float(i), float(i)*.5f});
  GainSchedule dense(knots);
  assert(dense.valid()&&!dense.empty());
  for (int i=0; i<32764; ++i){
    float x=i*.0625f;
    auto a=dense.gainsAt(-x);
    assert(a.kP == 8*x && a.kI == -4*x && a.kD == 2*x);
  }
  PID dynamic(4,0,0,4,true,dense);
  PID fixed(4,0,0,4,true,GainSchedule(knots,GainScheduleMode::MotionSetpoint));
  fixed.reset(7.f);
  auto allocations=totalAllocations;
  for (int i=0;i<250000;++i){
    float e=(i%257-128)*.0625f;
    assert(std::isfinite(dynamic.update(e)));
    assert(std::isfinite(fixed.update(e)));
  }
  assert(allocations==totalAllocations);
  for(bool flip:{false,true}) for(float windup:{0.f,7.f}){
    PID original(2.34f,.017f,19.f,windup,flip);
    float integral=0,prev=0;
    for(int i=0;i<10000;++i){
      float error=(i%827-400)*.03125f;
      integral+=error;
      if((error<0)!=(prev<0) && flip) integral=0;
      if(std::fabs(error)>windup && windup!=0) integral=0;
      float derivative=error-prev; prev=error;
      float expected=error*2.34f+integral*.017f+derivative*19.f;
      assert(std::bit_cast<uint32_t>(expected)==std::bit_cast<uint32_t>(original.update(error)));
    }
  }
  constexpr float max=std::numeric_limits<float>::max();
  auto extremes=GainSchedule({{0,-max,max,0},{1,max,-max,0}}).gainsAt(.5f);
  assert(std::isfinite(extremes.kP)&&std::isfinite(extremes.kI));
  auto one=GainSchedule({{4,3,2,1}});
  assert(one.valid() && one.gainsAt(1e20f).kP==3 && one.gainsAt(0).kP==3);
  std::puts("PASS 8192 knots; 32764 interpolation samples; 500000 updates with zero allocations; 40000 bit-identical legacy updates");
}
