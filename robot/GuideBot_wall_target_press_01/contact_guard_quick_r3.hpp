#pragma once
#include <array>
#include <cmath>
#include <algorithm>
// Detection only: no force command, no gain increase. Existing following limit stays immediate.
struct ContactGuardR2 {
 static constexpr double soft_residual_nm=3.0;
 static constexpr double soft_hold_s=.120;
 static constexpr double hard_raw_delta_nm=3.0;
 using A=std::array<double,5>;
 A base_tau{},base_gravity{},base_error{};
 double since=-1,error_since=-1; bool ready=false;
 struct Result { bool stop=false,hard=false,tracking=false,invalid=false; double raw=0,residual=0,extra=0; A raw_axis{},gravity_delta{},residual_axis{}; };
 void baseline(const A&t,const A&g,const A&e){base_tau=t;base_gravity=g;base_error=e;since=-1;error_since=-1;ready=true;}
 Result update(double now,const A&t,const A&g,const A&e){
  Result r;if(!ready||!std::isfinite(now)){r.stop=r.hard=r.invalid=true;return r;}
  for(int i=0;i<4;++i){
   if(!std::isfinite(t[i])||!std::isfinite(g[i])||!std::isfinite(e[i])){r.stop=r.hard=r.invalid=true;return r;}
   r.raw_axis[i]=t[i]-base_tau[i];
   // Only explain up to 0.5 Nm with the approximate URDF, never unlimited compensation.
   r.gravity_delta[i]=std::max(-.5,std::min(.5,g[i]-base_gravity[i]));
   r.residual_axis[i]=r.raw_axis[i]-r.gravity_delta[i];
   r.raw=std::max(r.raw,std::abs(r.raw_axis[i]));r.residual=std::max(r.residual,std::abs(r.residual_axis[i]));
   r.extra=std::max(r.extra,std::abs(e[i]-base_error[i]));
  }
  // Separate load detection from following error; neither proves button contact.
  // Absolute arm following limit in the native controller is unchanged.
  if(r.raw>=hard_raw_delta_nm){r.stop=r.hard=true;return r;}
  if(r.extra>=.05){r.stop=r.hard=r.tracking=true;return r;}
  if(r.extra>=.03){if(error_since<0||now<error_since)error_since=now;if(now-error_since>=.120){r.stop=r.tracking=true;return r;}}else error_since=-1;
  if(r.residual>=soft_residual_nm){if(since<0||now<since)since=now;r.stop=now-since>=soft_hold_s;}else since=-1;
  return r;
 }
};
