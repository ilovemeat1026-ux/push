#pragma once
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace base_policy {
struct BodyGyroGuard {
 double since=-1;
 bool stop(double now,double gyro){
  if(!std::isfinite(now)||!std::isfinite(gyro)||gyro>=.50)return true;
  if(gyro>=.35){if(since<0||now<since)since=now;return now-since>=.080;}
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
 if(!std::isfinite(speed)||!std::isfinite(duration)||(std::abs(speed-.20)>1e-6&&std::abs(speed-.30)>1e-6&&std::abs(speed-.35)>1e-6)||(std::abs(duration-.12)>1e-6&&std::abs(duration-.30)>1e-6))throw std::runtime_error("turn probe only permits 0.20/0.30/0.35rad/s and0.12/0.30s expiry");
}
inline double turn_command(double remaining,double speed=turn_command_speed){return std::copysign(speed,remaining);}
// Bounded yaw-only margin: gait roll/pitch must not stop a turn at takeoff.
inline double turn_brake_margin(double rate){
 if(!std::isfinite(rate)||rate<0)throw std::runtime_error("invalid turn feedback");
 return std::min(.024,.008+.10*rate+rate*rate/(2*1.5));
}
inline bool brake_turn(double remaining,double requested,double rate){
 if(!std::isfinite(remaining)||!std::isfinite(requested)||requested==0)return true;
 return remaining*std::copysign(1.,requested)<=turn_brake_margin(rate);
}
inline bool turn_progress(double requested,double actual,double drift){
 return std::isfinite(requested)&&std::isfinite(actual)&&std::isfinite(drift)&&
 std::abs(requested)>.0001&&actual*std::copysign(1.,requested)>=.005&&
 std::abs(requested-actual)<std::abs(requested)-.003&&drift<.04&&std::abs(actual)<.075;
}
inline bool extend_visual_stop(bool visual,bool cancelled,bool healthy,int stop_rc,
 double stop_path,double step_path,double path_limit,double yaw_change){
 return visual&&!cancelled&&healthy&&stop_rc==0&&std::isfinite(stop_path)&&
 std::isfinite(step_path)&&std::isfinite(path_limit)&&std::isfinite(yaw_change)&&
 stop_path<.12&&step_path<path_limit&&std::abs(yaw_change)<.075;
}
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
