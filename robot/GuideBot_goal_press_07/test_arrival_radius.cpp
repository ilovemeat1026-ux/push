#include "goal_policy.hpp"
#include <cassert>
#include <iostream>
int main(){
 assert(goal_policy::arrived(.05,0));assert(!goal_policy::arrived(.03,0,.025));assert(goal_policy::arrived(.02,0,.025));
 goal_policy::AxisMove a;a.arrival_radius=.025;a.component_tolerance=.025*.65;
 double x=0,y=0,vx=0,vy=0;bool reached=false;
 for(int i=0;i<1000;i++){auto c=a.update(i*.02,.08-x,.04-y,0,0,std::hypot(vx,vy)<.025);if(a.stopping){vx=vy=0;}else{vx+=std::max(-.012,std::min(.012,c[0]-vx));vy+=std::max(-.012,std::min(.012,c[1]-vy));}x+=(std::abs(vx)>=.2?vx:0)*.02;y+=(std::abs(vy)>=.2?vy:0)*.02;if(goal_policy::arrived(std::hypot(.08-x,.04-y),0,.025)){reached=true;break;}}
 assert(reached);std::cout<<"Separate coarse/correction tolerances and fine dead-zone simulation passed; no DDS.\n";
}
