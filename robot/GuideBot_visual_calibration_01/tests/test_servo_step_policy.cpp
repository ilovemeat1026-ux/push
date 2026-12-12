#include "../native/servo_step_policy.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace servo_step_policy;
int main(){
 Pose start{},q{};q[5]=-.55;q[8]=.4;auto hover=q;
 auto call=[&](std::vector<double> dq,double age,long long frame,bool calibration=false,bool contact=false,double seconds=0){return candidate(q,start,dq,age,frame,10,calibration,contact,hover,seconds);};
 auto rejects=[&](std::vector<double> dq,double age,long long frame,bool calibration=false,bool contact=false,double seconds=0){try{call(dq,age,frame,calibration,contact,seconds);return false;}catch(...){return true;}};
 assert(std::abs(call({.001,0,0},.1,11)[5]+.549)<1e-9);
 assert(rejects({.001,0,0},1.,11));assert(rejects({.001,0,0},.1,10));assert(rejects({.006,0,0},.1,11));
 assert(!rejects({.01,0,0},.1,11,true));assert(rejects({.02,0,0},.1,11,true));
 assert(rejects({std::numeric_limits<double>::quiet_NaN(),0,0},.1,11));assert(rejects({0,0},.1,11));
 assert(rejects({0,0,0},.1,11,false,true,9.));
 hover[5]=-.5;assert(rejects({0,0,0},.1,11,false,true,1.));hover=q;
 q[6]=.08;assert(rejects({0,.001,0},.1,11));
 Pose center=q;center[5]=-1.6;center[8]=1.58;q=center;hover=center;
 auto high=local_candidate(q,center,{.001,0,0},.1,11,10,false,false,hover,0);
 assert(std::abs(high[5]+1.599)<1e-8);
 bool blocked=false;try{auto far=q;far[5]+=.09;local_candidate(far,center,{0,0,0},.1,12,10,false,false,hover,0);}catch(...){blocked=true;}assert(blocked);
 std::cout<<"Servo step tests passed: freshness, frame order, step caps, calibration mode, finite data, contact travel/time and envelope. No DDS.\n";
}
