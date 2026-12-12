#pragma once
#include "arm_preset_plan.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
namespace visual_step {
struct Packet {double stamp;std::uint64_t request;std::int64_t kind;double dq[3];};
static_assert(sizeof(Packet)==48,"Python/native packet size mismatch");
inline bool fresh(const Packet& p,double now,std::uint64_t previous){return p.request>previous&&std::isfinite(now)&&std::isfinite(p.stamp)&&now>=p.stamp&&now-p.stamp<=.35;}
inline bool candidate(const Packet& p,double now,std::uint64_t previous,const std::array<double,10>& current,const std::array<double,10>& center,std::array<double,10>& out,std::string& failure){
 if(!fresh(p,now,previous)||p.kind!=1){failure="stale or invalid step";return false;}
 out=current;const int slots[3]={5,6,8};const double ranges[3]={.35,.175,.60};
 for(int a=0;a<3;++a){
  if(!std::isfinite(p.dq[a])||std::abs(p.dq[a])>.030001){failure="step exceeds 0.03rad";return false;}
  out[slots[a]]+=p.dq[a];if(std::abs(out[slots[a]]-center[slots[a]])>ranges[a]+1e-7){failure="tested motion envelope exhausted; adjust coarse pose";return false;}
 }
 if(out[8]<.174532925-1e-7){failure="elbow below 10deg";return false;}
 for(int i=0;i<10;++i)if(!std::isfinite(out[i])||out[i]<arm_preset::lo[i]||out[i]>arm_preset::hi[i]){failure="joint limit";return false;}
 return true;
}
}
