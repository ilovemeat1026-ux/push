#include "goal_policy.hpp"
#include <cassert>
#include <iostream>
int main(){
 assert(goal_policy::envelope(0,0,.035,.05,.04).empty());
 assert(!goal_policy::envelope(0,0,.035,.11,.04).empty());
 assert(!goal_policy::envelope(.6,-.2,.1,.65,.20).empty());
 bool bad=false;try{goal_policy::validate(.95,0,0);}catch(...){bad=true;}assert(bad);
 auto turn=goal_policy::command(.6,-.2,.1,0);assert(turn[0]==0&&turn[1]==0&&turn[2]>0);
 auto move=goal_policy::command(.6,-.2,0,0);assert(move[0]>0&&move[1]<0&&move[2]==0);assert(std::hypot(move[0],move[1])<=.250001);
 double x=0,y=0,yaw=0;bool reached=false;
 for(int i=0;i<1500;i++){double ew=std::atan2(std::sin(.1-yaw),std::cos(.1-yaw));auto c=goal_policy::command(.6-x,-.2-y,ew,yaw);double co=std::cos(yaw),si=std::sin(yaw);x+=(co*c[0]-si*c[1])*.02;y+=(si*c[0]+co*c[1])*.02;yaw+=c[2]*.02;if(goal_policy::arrived(std::hypot(.6-x,-.2-y),ew)){reached=true;break;}}
 assert(reached);assert(!goal_policy::arrived(.07,0));assert(!goal_policy::arrived(0,.03));
 std::cout<<"Goal policy regression and ideal kinematic simulation passed; no DDS or robot motion.\n";
}
