#include "../native/wall_4dof_logic.hpp"
#include "../native/wall_130_motion.hpp"
#include <cassert>
#include <iostream>
int main(){
 const double rad=3.141592653589793/180.;
 auto p=plan_jog("c 2",-1.2,.65,0,.77,0);assert(p.move&&std::abs(p.roll-2*rad)<1e-8);assert(p.shoulder==-1.2&&p.elbow==.65&&p.yaw==0);
 auto y=plan_jog("w 2",p.shoulder,p.elbow,p.roll,.77,p.yaw);assert(y.move&&std::abs(y.yaw-2*rad)<1e-8&&y.roll==p.roll);
 assert(plan_jog("c 20",-1.2,.65).move);assert(plan_jog("c -5",-1.2,.65).move);
 assert(!plan_jog("c 21",-1.2,.65).move);assert(!plan_jog("c -6",-1.2,.65).move);
 assert(plan_jog("w 8",-1.2,.65).move);assert(plan_jog("w -8",-1.2,.65).move);assert(!plan_jog("w 9",-1.2,.65).move);
 assert(!plan_jog("w nan",-1.2,.65).move);assert(!plan_jog("c 5 extra",-1.2,.65).move);
 assert(plan_jog("a 130",-1.2,.65).move);assert(plan_jog("e 10",-1.2,.65).move);
 wall_130_motion::Pose from{},goal{};goal[6]=20*rad;goal[7]=8*rad;auto next=wall_130_motion::segment(from,goal);assert(wall_130_motion::difference(from,next)<=.08000001);
 std::cout<<"4DOF independent-axis commands, inward/yaw limits, invalid input rejection, existing pitch/elbow controls and substep caps passed. No DDS.\n";
}
