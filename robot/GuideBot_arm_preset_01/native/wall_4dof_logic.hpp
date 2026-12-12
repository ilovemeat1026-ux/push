#pragma once
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
struct JogPlan {bool move=false;double shoulder=0,elbow=0,roll=0,yaw=0;};
inline JogPlan plan_jog(const std::string& key,double shoulder,double elbow,double roll=0,double initial_elbow=.77,double yaw=0){
 constexpr double rad=3.14159265358979323846/180.;
 JogPlan p;p.shoulder=shoulder;p.elbow=elbow;p.roll=roll;p.yaw=yaw;
 if(!std::isfinite(shoulder)||!std::isfinite(elbow)||!std::isfinite(roll)||!std::isfinite(yaw)||!std::isfinite(initial_elbow))return p;
 if(key=="u")p.shoulder-=.03;
 else if(key=="d")p.shoulder+=.03;
 else if(key=="b")p.elbow+=.03;
 else if(key=="s")p.elbow-=.03;
 else if(key=="n")p.shoulder-=.005;
 else if(key=="m")p.shoulder+=.005;
 else if(key=="f")p.elbow+=.005;
 else if(key=="v")p.elbow-=.005;
 else if(key=="i")p.roll+=.02;
 else if(key=="o")p.roll-=.02;
 else if(key=="j")p.yaw+=.02;
 else if(key=="k")p.yaw-=.02;
 else{
  std::istringstream input(key);std::string axis,extra;double degrees;
  if(!(input>>axis>>degrees)||!std::isfinite(degrees)||(input>>extra))return p;
  if(axis=="a"&&degrees>=0&&degrees<=130)p.shoulder=-degrees*rad;
  else if(axis=="e"&&degrees>=10&&degrees<=110)p.elbow=degrees*rad-initial_elbow;
  else if(axis=="c"&&degrees>=-5&&degrees<=20)p.roll=degrees*rad;
  else if(axis=="w"&&degrees>=-8&&degrees<=8)p.yaw=degrees*rad;
  else return p;
 }
 if(p.shoulder< -130*rad-1e-8||p.shoulder>1e-8||p.elbow+initial_elbow<10*rad-1e-8||p.elbow+initial_elbow>110*rad+1e-8||p.roll< -5*rad-1e-8||p.roll>20*rad+1e-8||std::abs(p.yaw)>8*rad+1e-8)return p;
 p.shoulder=std::max(-130*rad,std::min(0.,p.shoulder));p.move=true;return p;
}
