// Standalone geometry invariants. Run from repo root:
// c++ -std=c++17 -O2 tests/pursuit_geometry.cpp -o /tmp/pluslib_geometry && /tmp/pluslib_geometry
#include "../src/lemlib/chassis/motions/coordinatePathGeometry.hpp"
#include <cassert>
#include <iostream>
using namespace pluslib_detail;
static bool near(float a,float b) { return std::fabs(a-b)<1e-3f; }
int main() {
    Route r;
    assert(r.append({0,0}) && r.append({0,10}) && r.append({0,10}));
    assert(r.nodes.size()==2 && !r.append({NAN,0}));
    assert(r.append({10,10}));
    r.advance({0,4},8);
    assert(near(r.s,4)); assert(near(r.carrot(8).x,2)); assert(near(r.carrot(8).y,10));
    r.advance({0,1},8); assert(near(r.s,4)); // no regress on noisy samples
    assert(near(curvature({0,0},0,{3,4}),6.f/25));
    assert(near(curvature({0,0},0,{-3,4}),-6.f/25));
    assert(near(curvature({0,0},0,{0,0}),0));
    Route back;
    for (auto p:{XY{0,0},{0,9},{0,1}}) assert(back.append(p));
    back.advance({0,2},20);
    assert(back.segment==0 && near(back.carrot(20).y,9)); // cannot skip overlapping return leg
    back.advance({0,9},20); assert(back.segment==1 && near(back.carrot(20).y,1));
    Route loop;
    for (auto p:{XY{0,0},{10,10},{10,0},{0,10},{0,0}}) assert(loop.append(p));
    loop.advance({5,5},5); assert(loop.segment==0 && loop.s<8); // first crossing, not late branch
    assert(distance(loop.carrot(5),{5,5})>4.9f);
    // Crossing the first endpoint must not reuse its loose gate for the second corner.
    Route changing;
    for (auto p:{XY{0,0},{0,4},{4,4},{4,12}}) assert(changing.append(p));
    changing.advanceWithLookahead({3,7},[](std::size_t i) { return i==0?8.f:1.f; });
    assert(changing.segment==1);
    changing.advanceWithLookahead({4,4},[](std::size_t) { return 1.f; });
    assert(changing.segment==2);
    Route dense;
    for(int i=0;i<=4000;++i) assert(dense.append({0,i*0.01f}));
    dense.advance({0,4},8);
    assert(near(dense.s,4) && near(dense.carrot(8).y,12));
    std::cout<<"coordinate pursuit geometry passed\n";
}
