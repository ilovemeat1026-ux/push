#include "goal_policy.hpp"
#include <cassert>
#include <iostream>
void scenario(double tx,double ty){
 goal_policy::AxisMove a;double x=0,y=0,vx=0,vy=0;bool reached=false;
 for(int i=0;i<1500;++i){double now=i*.02;auto c=a.update(now,tx-x,ty-y,0,0,std::hypot(vx,vy)<.025);
  assert(c[0]==0||c[1]==0);if(std::hypot(c[0],c[1])>0)assert(std::abs(std::hypot(c[0],c[1])-.25)<1e-9);
  if(a.stopping){vx=vy=0;}else{vx+=std::max(-.012,std::min(.012,c[0]-vx));vy+=std::max(-.012,std::min(.012,c[1]-vy));}
  // Reproduce the reported per-axis dead zone; low commands generate no translation.
  x+=(std::abs(vx)>=.2?vx:0)*.02;y+=(std::abs(vy)>=.2?vy:0)*.02;
  if(goal_policy::arrived(std::hypot(tx-x,ty-y),0)){reached=true;break;}
 }
 assert(reached);
}
int main(){
 goal_policy::AxisMove a;auto c=a.update(0,.157,-.185,0,0,true);assert(c[0]==0&&c[1]==-.25);
 c=a.update(.1,.18,-.17,0,0,false);assert(c[0]==0&&c[1]==-.25); // latch, do not alternate every tick
 c=a.update(.2,.18,-.03,0,0,false);assert(a.stopping&&c[0]==0&&c[1]==0);
 a.update(.3,.18,-.03,0,0,true);a.update(.95,.18,-.03,0,0,true);c=a.update(1.,.18,-.03,0,0,true);assert(c[0]==.25&&c[1]==0);
 scenario(.157,-.185);scenario(.54,-.24);scenario(.25,0);scenario(0,-.25);
 assert(!goal_policy::arrived(.061,0));assert(goal_policy::arrived(.059,0));
 std::cout<<"Axis latching, stationary transition and dead-zone simulations passed; no DDS.\n";
}
