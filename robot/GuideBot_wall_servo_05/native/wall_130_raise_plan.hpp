#pragma once
#include <array>
#include <vector>
#include <cmath>
#include <stdexcept>
namespace wall_raise {
using Pose=std::array<double,10>;
inline std::vector<Pose> plan(const Pose& start,const Pose& observation){
 Pose goal=start;goal[5]-=1.2217304763960306;goal[8]+=.65;
 double max_delta=0;for(size_t i=0;i<10;++i){if(!std::isfinite(start[i])||!std::isfinite(observation[i]))throw std::runtime_error("nonfinite raise plan");max_delta=std::max(max_delta,std::abs(goal[i]-observation[i]));}
 int count=std::max(1,int(std::ceil(max_delta/.10)));std::vector<Pose> result;
 for(int step=1;step<=count;++step){Pose pose{};for(size_t i=0;i<10;++i)pose[i]=observation[i]+(goal[i]-observation[i])*double(step)/count;result.push_back(pose);}
 return result;
}
inline double duration(const Pose& a,const Pose& b){double delta=0;for(size_t i=0;i<10;++i)delta=std::max(delta,std::abs(a[i]-b[i]));return std::max(1.5,delta/.04);}
}
