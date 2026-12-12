#pragma once
#include "visual_step_packet.hpp"
namespace calibration_session {
inline bool accept(const visual_step::Packet& p,double now,std::uint64_t prior,bool complete){
 if(!complete||p.kind!=5||!visual_step::fresh(p,now,prior))return false;
 for(double v:p.dq)if(!std::isfinite(v)||v!=0)return false;
 return true;
}
}
