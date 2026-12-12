#pragma once
#include "acquire_settle.hpp"
#include <array>
#include <algorithm>
#include <cmath>
namespace balanced_guard {
using Decision=acquire_guard::Decision;
class Settling {
 bool holding_=false;double hold_since_=-1,quiet_since_=-1,last_=-1,paused_=0,fast_since_=-1;
 std::array<double,12> anchor_{};const char* reason_="";
 Decision abort(const char* reason){reason_=reason;return Decision::Abort;}
 public:
 const char* reason()const{return reason_;}
 Decision update(double now,double leg,double gyro,const std::array<double,12>& q){
  if(!std::isfinite(now)||!std::isfinite(leg)||!std::isfinite(gyro)||leg<0||gyro<0||(last_>=0&&now<last_))return abort("invalid balance observation");
  for(double v:q)if(!std::isfinite(v))return abort("nonfinite leg position");
  if(gyro>=.15)return abort("body angular speed reached limit");
  if(leg>=.40)return abort("leg speed reached immediate 0.40rad/s limit");
  if(holding_&&last_>=0)paused_+=now-last_;
  last_=now;
  if(paused_>=5.)return abort("balance pauses exceeded 5 seconds");
  // Every leg-speed excursion freezes the trajectory immediately. Only ownership release is debounced.
  if(leg>=.18){
   if(!holding_){holding_=true;hold_since_=now;anchor_=q;}
   quiet_since_=-1;
  }
  if(leg>=.25){
   if(fast_since_<0)fast_since_=now;
   if(now-fast_since_>=.050)return abort("leg speed exceeded 0.25rad/s for 50ms");
  }else fast_since_=-1;
  if(!holding_)return Decision::Continue;
  double displacement=0;for(size_t i=0;i<q.size();++i)displacement=std::max(displacement,std::abs(q[i]-anchor_[i]));
  if(displacement>=.020)return abort("leg position changed 0.02rad during balance hold");
  if(now-hold_since_>=3.)return abort("balance did not settle within 3 seconds");
  if(leg<.18){
   if(quiet_since_<0)quiet_since_=now;
   if(now-quiet_since_>=.2){holding_=false;return Decision::Continue;}
  }
  return Decision::Hold;
 }
};
}
