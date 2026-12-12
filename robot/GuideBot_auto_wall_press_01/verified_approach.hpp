#pragma once
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <sstream>
namespace verified_approach {
inline bool dropout_reason(const std::string& reason){
 if(reason.empty())return false;
 std::istringstream in(reason);std::string token;while(std::getline(in,token,','))if(token!="target_lost"&&token!="depth_missing"&&token!="depth_invalid"&&token!="depth_out_of_range")return false;return true;
}
struct Goal {
 double x=0,y=0,initial_x=0,initial_y=0,dx=0,dy=0;
 double length()const{return std::hypot(dx,dy);}
 void validate(double yaw,bool planned)const{
  for(double v:{x,y,initial_x,initial_y,dx,dy,yaw})if(!std::isfinite(v))throw std::runtime_error("nonfinite verified stance request");
  if(!planned||std::abs(yaw)>1e-6||length()<.008||length()>1.50001||dx<-.12||std::abs(dy)>.55||x<.40||x>.56||std::abs(y)>.25||initial_x<.32||initial_x>2.||std::abs(initial_y)>.65||std::abs(initial_x-x-dx)>.005||std::abs(initial_y-y-dy)>.005)throw std::runtime_error("verified stance envelope or plan binding invalid");
 }
 // Live torso coordinates rotate with base yaw. Compare them in the starting frame.
 bool live_valid(double now,double frame,double target,bool camera,double forward,double lateral,double moved_x,double moved_y,double yaw)const{
  for(double v:{now,frame,target,forward,lateral,moved_x,moved_y,yaw})if(!std::isfinite(v))return false;
  double px=std::cos(yaw)*forward-std::sin(yaw)*lateral;
  double py=std::sin(yaw)*forward+std::cos(yaw)*lateral;
  return camera&&now-frame>=0&&now-frame<.35&&now-target>=0&&now-target<.25&&forward>=.32&&forward<=2.&&std::abs(lateral)<=.65&&std::hypot(px-(initial_x-moved_x),py-(initial_y-moved_y))<.10;
 }
 double remaining(double forward,double lateral,double yaw)const{
  double px=std::cos(yaw)*forward-std::sin(yaw)*lateral;
  double py=std::sin(yaw)*forward+std::cos(yaw)*lateral;
  return ((px-x)*dx+(py-y)*dy)/length();
 }
 bool arrived(double forward,double lateral)const{return std::hypot(forward-x,lateral-y)<.025;}
};
}
