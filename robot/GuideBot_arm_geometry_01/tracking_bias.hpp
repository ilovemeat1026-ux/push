#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
struct TrackingBias {
 std::array<double,10> bias{};
 static double clamp(double v,double lo,double hi){return std::max(lo,std::min(hi,v));}
 std::array<double,10> update(const std::array<double,10>& reference,const std::array<double,10>& actual,double dt,bool enabled){
  if(!std::isfinite(dt)||dt<0||dt>.050)throw std::runtime_error("invalid bias update period");
  auto command=reference;const std::array<double,4> bounds{{.10,.05,.035,.04}};
  for(int i=0;i<10;++i)if(!std::isfinite(reference[i])||!std::isfinite(actual[i]))throw std::runtime_error("nonfinite bias input");
  for(int i=5;i<=8;++i){
   const double error=reference[i]-actual[i];
   if(enabled&&std::abs(error)<.12)bias[i]=clamp(bias[i]+clamp(.4*error,-.015,.015)*dt,-bounds[i-5],bounds[i-5]);
   command[i]+=bias[i];
  }
  return command;
 }
 static void check(){
  TrackingBias c;std::array<double,10> r{},a{};auto cmd=r;
  for(int k=0;k<20000;++k){a=cmd;a[5]+=.09;a[6]+=.025;a[8]+=.02;auto old=c.bias;cmd=c.update(r,a,.002,true);for(int i=0;i<10;++i)if(std::abs(c.bias[i]-old[i])>.000030001)throw std::runtime_error("bias slew test");}
  if(std::abs(a[5])>.001||std::abs(a[6])>.001||std::abs(a[8])>.001)throw std::runtime_error("bias convergence test");
  auto old=c.bias;c.update(r,a,.002,false);if(c.bias!=old)throw std::runtime_error("bias pause test");
  a.fill(0);a[5]=-.11;for(int k=0;k<30000;++k)c.update(r,a,.002,true);
  if(c.bias[5]>.1000001)throw std::runtime_error("bias saturation test");
  for(int i:{0,1,2,3,4,9})if(c.bias[i]!=0)throw std::runtime_error("bias fixed-axis test");
 }
};
