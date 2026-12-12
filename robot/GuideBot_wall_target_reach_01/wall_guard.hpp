#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
struct WallGuard {
 using M=std::array<double,16>;using V=std::array<double,3>;
 std::array<M,5> origins;std::array<V,5> axes;std::array<V,8> corners;V target,normal;double captured=0;
 static M identity(){M m{};for(int i=0;i<4;++i)m[5*i]=1;return m;}
 static M multiply(const M&a,const M&b){M c{};for(int i=0;i<4;++i)for(int j=0;j<4;++j)for(int k=0;k<4;++k)c[4*i+j]+=a[4*i+k]*b[4*k+j];return c;}
 explicit WallGuard(const nlohmann::json& d){
  auto g=d.at("wall_guard");origins=g.at("origins").get<std::array<M,5>>();axes=g.at("axes").get<std::array<V,5>>();corners=g.at("corners").get<std::array<V,8>>();target=d.at("scene").at("target_torso_m").get<V>();normal=d.at("scene").at("normal_torso").get<V>();captured=d.at("scene").at("measured_monotonic").get<double>();
  for(auto m:origins)for(auto v:m)if(!std::isfinite(v))throw std::runtime_error("invalid wall model");
  for(auto a:axes){double n=0;for(auto v:a){if(!std::isfinite(v))throw std::runtime_error("invalid model axis");n+=v*v;}if(std::abs(n-1)>.001)throw std::runtime_error("invalid model axis norm");}
  for(auto p:corners)for(auto v:p)if(!std::isfinite(v))throw std::runtime_error("invalid hand corner");
  double norm=0;for(int i=0;i<3;++i){if(!std::isfinite(normal[i])||!std::isfinite(target[i]))throw std::runtime_error("invalid wall plane");norm+=normal[i]*normal[i];}if(std::abs(norm-1)>.001||!std::isfinite(captured))throw std::runtime_error("invalid wall plane norm");
 }
 double clearance(const std::array<double,10>& q)const{
  M T=identity();
  for(int k=0;k<5;++k){double a=q[k+5],c=std::cos(a),s=std::sin(a),x=axes[k][0],y=axes[k][1],z=axes[k][2],v=1-c;M r=identity();
   r[0]=c+x*x*v;r[1]=x*y*v-z*s;r[2]=x*z*v+y*s;r[4]=y*x*v+z*s;r[5]=c+y*y*v;r[6]=y*z*v-x*s;r[8]=z*x*v-y*s;r[9]=z*y*v+x*s;r[10]=c+z*z*v;T=multiply(multiply(T,origins[k]),r);
  }
  double out=std::numeric_limits<double>::infinity();for(auto p:corners){double d=0;for(int i=0;i<3;++i){double w=T[4*i+3];for(int j=0;j<3;++j)w+=T[4*i+j]*p[j];d+=(w-target[i])*normal[i];}if(d<out)out=d;}return out;
 }
};
