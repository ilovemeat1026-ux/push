#pragma once
#include <array>
#include <cmath>
#include <algorithm>
// Detection only: no force command, no gain increase. Existing following limit stays immediate.
struct ContactGuardR2 {
 using A=std::array<double,5>;
 A base_tau{},base_gravity{},base_error{};
 double since=-1; bool ready=false;
 struct Result { bool stop=false,hard=false; double raw=0,residual=0,extra=0; A raw_axis{},gravity_delta{},residual_axis{}; };
 void baseline(const A&t,const A&g,const A&e){base_tau=t;base_gravity=g;base_error=e;since=-1;ready=true;}
 Result update(double now,const A&t,const A&g,const A&e){
  Result r;if(!ready||!std::isfinite(now)){r.stop=r.hard=true;return r;}
  for(int i=0;i<4;++i){
   if(!std::isfinite(t[i])||!std::isfinite(g[i])||!std::isfinite(e[i])){r.stop=r.hard=true;return r;}
   r.raw_axis[i]=t[i]-base_tau[i];
   // Only explain up to 0.5 Nm with the approximate URDF, never unlimited compensation.
   r.gravity_delta[i]=std::max(-.5,std::min(.5,g[i]-base_gravity[i]));
   r.residual_axis[i]=r.raw_axis[i]-r.gravity_delta[i];
   r.raw=std::max(r.raw,std::abs(r.raw_axis[i]));r.residual=std::max(r.residual,std::abs(r.residual_axis[i]));
   r.extra=std::max(r.extra,std::abs(e[i]-base_error[i]));
  }
  // Preserve original 0.02 rad extra following guard, plus a raw-load backstop.
  if(r.extra>=.02||r.raw>=2.){r.stop=r.hard=true;return r;}
  if(r.residual>=1.){if(since<0||now<since)since=now;r.stop=now-since>=.080;}else since=-1;
  return r;
 }
};
