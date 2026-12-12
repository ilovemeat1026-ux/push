#pragma once
#include "press_guard.hpp"
struct PressGuardR2:PressGuard {
 std::array<double,5> masses;std::array<V,5> centers;V gravity;
 explicit PressGuardR2(const nlohmann::json&d):PressGuard(d){auto g=d.at("gravity_contact_model");masses=g.at("masses_kg").get<std::array<double,5>>();centers=g.at("centers_m").get<std::array<V,5>>();gravity=g.at("gravity_torso_m_s2").get<V>();
  double norm=0;for(double v:gravity){if(!std::isfinite(v))throw std::runtime_error("invalid gravity");norm+=v*v;}if(std::abs(norm-9.80665*9.80665)>.1)throw std::runtime_error("invalid gravity norm");
  for(int k=0;k<5;++k){if(!std::isfinite(masses[k])||masses[k]<=0||masses[k]>2)throw std::runtime_error("invalid arm mass");for(double v:centers[k])if(!std::isfinite(v)||std::abs(v)>.3)throw std::runtime_error("invalid arm COM");}}
 std::array<double,5> gravity_torque(const std::array<double,10>&q)const {
  M T=identity();std::array<V,5>pos{},axis{};std::array<double,5>out{};
  for(int k=0;k<5;++k){T=multiply(T,origins[k]);for(int i=0;i<3;++i){pos[k][i]=T[4*i+3];for(int j=0;j<3;++j)axis[k][i]+=T[4*i+j]*axes[k][j];}
   double a=q[k+5],c=std::cos(a),s=std::sin(a),x=axes[k][0],y=axes[k][1],z=axes[k][2],v=1-c;M r=identity();r[0]=c+x*x*v;r[1]=x*y*v-z*s;r[2]=x*z*v+y*s;r[4]=y*x*v+z*s;r[5]=c+y*y*v;r[6]=y*z*v-x*s;r[8]=z*x*v-y*s;r[9]=z*y*v+x*s;r[10]=c+z*z*v;T=multiply(T,r);
   V com{};for(int i=0;i<3;++i){com[i]=T[4*i+3];for(int j=0;j<3;++j)com[i]+=T[4*i+j]*centers[k][j];}
   V F{};for(int i=0;i<3;++i)F[i]=masses[k]*gravity[i];
   for(int j=0;j<=k;++j){V d{{com[0]-pos[j][0],com[1]-pos[j][1],com[2]-pos[j][2]}};V cross{{d[1]*F[2]-d[2]*F[1],d[2]*F[0]-d[0]*F[2],d[0]*F[1]-d[1]*F[0]}};for(int i=0;i<3;++i)out[j]-=axis[j][i]*cross[i];}
  }return out;
 }
};
