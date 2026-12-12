#pragma once
#include <cmath>
#include <string>
namespace visual_calibration {
struct VisionGate {
 double last_valid=-1;bool valid=false;
 void update(double now,bool v){valid=v;last_valid=now;}
 bool ready(double now)const{return valid&&last_valid>=0&&now>=last_valid&&now-last_valid<=.4;}
};
enum class VisionDecision {Continue, Hold, Abort};
struct VisionWait {
 double began=-1,stable=-1,total=0;
 VisionDecision update(double now,bool valid){
  if(!std::isfinite(now))return VisionDecision::Abort;
  if(began<0){if(valid)return VisionDecision::Continue;began=now;stable=-1;}
  if(now-began>=2.||total+now-began>=5.)return VisionDecision::Abort;
  if(!valid){stable=-1;return VisionDecision::Hold;}
  if(stable<0)stable=now;
  if(now-stable<.20)return VisionDecision::Hold;
  total+=now-began;began=-1;stable=-1;return VisionDecision::Continue;
 }
};
inline bool control_gap_healthy(double seconds){return std::isfinite(seconds)&&seconds>=0&&seconds<=.050;}
struct Point {int slot;double offset;std::string label;bool done;};
struct Schedule {
 bool started=false,finished=false;
 Point at(double elapsed)const{
  if(!std::isfinite(elapsed)||elapsed<0)return {-1,0,"invalid",true};
  // Shoulder needs a larger command probe to resolve its measured deadband.
  const int slots[3]={5,6,8};int axis=0;double t=elapsed;
  while(axis<3){const double duration=axis==0?15.5:11.5;if(t<duration)break;t-=duration;++axis;}
  if(axis>=3)return {-1,0,"complete",true};
  const double amplitude=axis==0?.04:.02,move_time=axis==0?4.:2.;
  std::string prefix=std::to_string(axis)+":";
  if(t<2.5)return {slots[axis],0,prefix+"base",false};
  if(t<2.5+move_time)return {slots[axis],amplitude*(t-2.5)/move_time,prefix+"moving_out",false};
  if(t<5.+move_time)return {slots[axis],amplitude,prefix+"step",false};
  if(t<5.+2*move_time)return {slots[axis],amplitude*(5.+2*move_time-t)/move_time,prefix+"moving_back",false};
  return {slots[axis],0,prefix+"returned",false};
 }
};
}
