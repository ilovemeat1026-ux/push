#pragma once
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace base_policy {
struct StopWindow {
 double since=-1;
 bool update(double now,bool quiet){
  if(!std::isfinite(now)){since=-1;return false;}
  if(!quiet){since=-1;return false;}
  if(since<0||now<since)since=now;
  return now-since>=.60;
 }
};
constexpr double gyro_soft_limit=.45,gyro_soft_duration=.200,gyro_hard_limit=.65;
struct BodyGyroGuard {
 double since=-1;
 bool stop(double now,double gyro){
  if(!std::isfinite(now)||!std::isfinite(gyro)||gyro>=gyro_hard_limit)return true;
  if(gyro>=gyro_soft_limit){if(since<0||now<since)since=now;return now-since>=gyro_soft_duration;}
  since=-1;return false;
 }
};
struct BodySpeedGuard {
 double since=-1;
 bool stop(double now,double speed){
  if(!std::isfinite(now)||!std::isfinite(speed)||speed>=.60)return true;
  if(speed>=.40){if(since<0||now<since)since=now;return now-since>=.080;}
  since=-1;return false;
 }
};
struct ArmsDownGuard {
 double since=-1;
 bool stop(double now,bool down){
  if(!std::isfinite(now))return true;
  if(down){since=-1;return false;}
  if(since<0||now<since)since=now;
  return now-since>=.120;
 }
};
constexpr double turn_command_speed=.30;
inline void validate_turn_test(double speed,double duration){
 if(!std::isfinite(speed)||!std::isfinite(duration)||(std::abs(speed-.20)>1e-6&&std::abs(speed-.30)>1e-6)||(std::abs(duration-.12)>1e-6&&std::abs(duration-.30)>1e-6))throw std::runtime_error("turn probe only permits 0.20/0.30rad/s and0.12/0.30s expiry");
}
inline double turn_command(double remaining,double speed=turn_command_speed){return std::copysign(speed,remaining);}
inline bool brake_turn(double remaining){return std::abs(remaining)<=.020;}
constexpr double translation_speed=.25;
constexpr double max_feedback_speed=.40;
constexpr double waist_step_change_limit=.12;
inline bool waist_still(double speed){return std::isfinite(speed)&&std::abs(speed)<.10;}
inline bool waist_step_ok(double origin,double current){return std::isfinite(origin)&&std::isfinite(current)&&std::abs(std::atan2(std::sin(current-origin),std::cos(current-origin)))<waist_step_change_limit;}
inline void validate_speed(double v){if(!std::isfinite(v)||(std::abs(v-.25)>1e-6&&std::abs(v-.30)>1e-6))throw std::runtime_error("translation speed must be 0.25 or 0.30m/s");}
inline double brake_distance(double measured_speed){return .015+.12*measured_speed+measured_speed*measured_speed/(2*.5);}
inline bool brake_translation(double remaining,double forward_progress,double speed){return remaining<=0||(forward_progress>=.008&&remaining<=brake_distance(speed));}
inline bool allowed_fsm(int id){return id==500||id==501||id==801;}
inline double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
inline double limit(double a,double b){return std::max(-b,std::min(b,a));}
inline void validate(double x,double y,double yaw){if((std::hypot(x,y)<1e-6&&std::abs(yaw)<1e-6)||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(yaw)||std::hypot(x,y)>.30001||std::abs(yaw)>.052361||((std::hypot(x,y)>.0001)&&(std::abs(yaw)>.0001)))throw std::runtime_error("base step envelope exceeded");}
inline bool arrived(double x,double y,double yaw,bool turning){return turning?std::abs(yaw)<.012:std::hypot(x,y)<.002;}
}
