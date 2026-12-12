#include "goal_policy.hpp"
#include <cassert>
#include <iostream>
int main(){
 auto c=goal_policy::command(.6,-.2,.12,0);assert(c[0]==0&&c[1]==0&&std::abs(c[2]-.30)<1e-9);
 assert(goal_policy::command(0,0,-.12,0)[2]==-.30);
 assert(goal_policy::turn_brake(.03,.2));assert(!goal_policy::turn_brake(.12,.2));assert(!goal_policy::turn_brake(.03,-.2));
 goal_policy::TurnResponse g;assert(!g.failed(0,.30,0));assert(!g.failed(2.9,.30,0));assert(g.failed(3.01,.30,0));
 assert(!g.failed(4,0,0));assert(!g.failed(5,.30,0));assert(!g.failed(7,.30,.01));assert(!g.failed(9,.30,.02));
 goal_policy::TurnResponse cross;assert(!cross.failed(0,.30,3.14));assert(!cross.failed(2,.30,-3.13));
 std::cout<<"Turn response, direction, early brake, wraparound and reset tests passed; no DDS.\n";
}
