#pragma once
#include <algorithm>
#include <array>
#include <cmath>
namespace wall_130_motion {
using Pose=std::array<double,10>;
inline double difference(const Pose& a,const Pose& b){double d=0;for(size_t i=0;i<a.size();++i)d=std::max(d,std::abs(a[i]-b[i]));return d;}
inline Pose segment(const Pose& from,const Pose& goal){double d=difference(from,goal),f=d>0?std::min(1.,.08/d):1.;Pose to{};for(size_t i=0;i<to.size();++i)to[i]=from[i]+(goal[i]-from[i])*f;return to;}
}
