#include "../native/wall_130_logic.hpp"
#include "../native/wall_130_motion.hpp"
#include "../native/wall_130_raise_plan.hpp"
#include <cassert>
#include <iostream>
int main(){
 const double rad=3.141592653589793/180.;
 auto p=plan_jog("a 130",-.55,.4);assert(p.move&&std::abs(p.shoulder+130*rad)<1e-9);
 assert(!plan_jog("a 130.01",-.55,.4).move);assert(!plan_jog("a -1",-.55,.4).move);
 assert(!plan_jog("a nan",-.55,.4).move);assert(!plan_jog("a 90 extra",-.55,.4).move);
 assert(plan_jog("e 10",-.55,.4).move);assert(plan_jog("e 110",-.55,.4).move);
 assert(!plan_jog("e 9",-.55,.4).move);assert(!plan_jog("e 111",-.55,.4).move);
 assert(plan_jog("s",-.55,0).move);assert(!plan_jog("ARM_PRESS",-.55,.4).move);
 wall_raise::Pose start{},current{},goal{};start[5]=.25;start[8]=.77;current=start;goal=start;goal[5]-=130*rad;goal[8]=110*rad;
 for(int i=0;i<100;++i){auto next=wall_130_motion::segment(current,goal);assert(wall_130_motion::difference(current,next)<=.08000001);double duration=wall_raise::duration(current,next);assert(wall_130_motion::difference(current,next)/duration<=.0400001);current=next;}
 assert(wall_130_motion::difference(current,goal)<1e-8);
 auto observation=start;observation[5]-=.55;observation[8]+=.4;auto path=wall_raise::plan(start,observation);assert(std::abs(path.back()[5]-(start[5]-70*rad))<1e-8);
 std::cout<<"130-degree parser/limits, elbow extension, bounded substeps/speed and 70-degree preparation tests passed. No DDS.\n";
}
