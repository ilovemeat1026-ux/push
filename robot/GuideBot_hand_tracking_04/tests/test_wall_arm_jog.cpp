#include "../native/wall_jog_logic.hpp"
#include <cassert>
#include <iostream>
int main(){
 double shoulder=-.55,elbow=.4,roll=0;int accepted=0;
 for(int i=0;i<100;++i){auto p=plan_jog("u",shoulder,elbow,roll);if(!p.move)break;assert(std::abs(p.shoulder-shoulder)<=.0300001);shoulder=p.shoulder;accepted++;}
 assert(accepted>30&&shoulder>=-1.900001);assert(!plan_jog("u",shoulder,elbow,roll).move);
 for(const auto* key:{"a","ARM_PRESS","uu","t","g"})assert(!plan_jog(key,shoulder,elbow,roll).move);
 assert(!plan_jog("u",NAN,elbow,roll).move);
 std::cout<<"Wall preparation bounds, single-step limit and rejected press/batch commands passed; no DDS.\n";
}
