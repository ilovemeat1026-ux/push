#pragma once
#include "wall_guard.hpp"
#include <vector>
struct PressGuard:WallGuard{
 std::vector<V> support;double clearance_offset=0;
 explicit PressGuard(const nlohmann::json&d):WallGuard(d){clearance_offset=d.value("contact_clearance_offset_m",0.);if(!std::isfinite(clearance_offset)||clearance_offset<0||clearance_offset>.03)throw std::runtime_error("invalid bounded contact clearance correction");support=d.at("support_points").get<std::vector<V>>();if(support.empty()||support.size()>2000)throw std::runtime_error("invalid contact support model");for(auto p:support)for(auto v:p)if(!std::isfinite(v))throw std::runtime_error("invalid contact point");}
 double mesh_clearance(const std::array<double,10>&q)const{
  M T=identity();for(int k=0;k<5;++k){double a=q[k+5],c=std::cos(a),s=std::sin(a),x=axes[k][0],y=axes[k][1],z=axes[k][2],v=1-c;M r=identity();r[0]=c+x*x*v;r[1]=x*y*v-z*s;r[2]=x*z*v+y*s;r[4]=y*x*v+z*s;r[5]=c+y*y*v;r[6]=y*z*v-x*s;r[8]=z*x*v-y*s;r[9]=z*y*v+x*s;r[10]=c+z*z*v;T=multiply(multiply(T,origins[k]),r);}
  double out=1e9;for(auto p:support){double d=0;for(int i=0;i<3;++i){double w=T[4*i+3];for(int j=0;j<3;++j)w+=T[4*i+j]*p[j];d+=(w-target[i])*normal[i];}out=std::min(out,d);}return out+clearance_offset;
 }
};
