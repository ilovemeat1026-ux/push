#pragma once
#include <cmath>
#include <algorithm>
namespace live_approach {
constexpr double stop_forward=.50;
inline bool valid(double now,double frame_time,double target_time,bool camera,double forward,double lateral){
 return std::isfinite(now)&&std::isfinite(frame_time)&&std::isfinite(target_time)&&std::isfinite(forward)&&std::isfinite(lateral)&&camera&&
 now-frame_time>=0&&now-frame_time<.35&&now-target_time>=0&&now-target_time<.80&&forward>=.32&&forward<=2.0&&std::abs(lateral)<=.20;
}
inline void validate_request(double x,double y,double yaw){
 if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(yaw)||x<=0||x>1.50001||std::abs(y)>1e-6||std::abs(yaw)>1e-6)throw std::runtime_error("invalid continuous approach envelope");
}
// Stop according to the current distance, never a periodic 10/30cm checkpoint.
inline bool brake(double forward,double measured_speed){return forward-stop_forward<=base_policy::brake_distance(measured_speed);}
}
