#pragma once
#include <cmath>
#include <algorithm>
// A wall-limit stop may withdraw; stale feedback, body motion and remote stop may not.
struct ContactRetreatPolicy {
 double floor=0,best=0;
 void begin(double gap){floor=std::min(-.005,gap-.001);best=gap;}
 bool observe(double gap){
  if(!std::isfinite(gap)||gap<floor||gap<best-.003)return false;
  best=std::max(best,gap);return true;
 }
 bool target(double gap,double current_gap)const{
  return std::isfinite(gap)&&std::isfinite(current_gap)&&gap>=current_gap-.0005;
 }
};
