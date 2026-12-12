#pragma once
#include <cmath>
#include <algorithm>
namespace preposition05 {
inline bool target(double current,double origin,bool raise,double& out){
 if(!std::isfinite(current)||!std::isfinite(origin)||std::abs(current-origin)>.175001)return false;
 out=std::max(origin-.175,std::min(origin,current+(raise?-.03:.03)));
 return std::abs(out-current)>1e-6;
}
}
