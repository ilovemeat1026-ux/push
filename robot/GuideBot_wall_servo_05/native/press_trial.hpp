#pragma once
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <string>
namespace press_trial {
using Pose=std::array<double,10>;
inline bool valid(const Pose& hover,const Pose& contact){
 double largest=0;
 for(size_t i=0;i<hover.size();++i){
  if(!std::isfinite(hover[i])||!std::isfinite(contact[i]))return false;
  double difference=std::abs(contact[i]-hover[i]);largest=std::max(largest,difference);
  if((i==5||i==8)?difference>.01500001:difference>1e-7)return false;
 }
 return largest>=.001;
}
inline bool close(const Pose& a,const Pose& b,double tolerance=.001){
 for(size_t i=0;i<a.size();++i)if(!std::isfinite(a[i])||!std::isfinite(b[i])||std::abs(a[i]-b[i])>tolerance)return false;
 return true;
}
inline bool can_arm(bool have_hover,bool have_contact,const Pose& hover,const Pose& contact,const Pose& commanded,const Pose& measured){
 return have_hover&&have_contact&&valid(hover,contact)&&close(commanded,hover)&&close(measured,hover,.06);
}
inline bool can_execute(bool armed,bool have_hover,bool have_contact,const Pose& hover,const Pose& contact,const Pose& commanded,const Pose& measured){
 return armed&&can_arm(have_hover,have_contact,hover,contact,commanded,measured);
}
class Pulse {
public:
 void begin(const Pose& hover,const Pose& contact,double now){
  if(!valid(hover,contact)||!std::isfinite(now))throw std::runtime_error("invalid taught press path");
  from_=hover;to_=contact;began_=now;active_=true;retreat_=false;
 }
 void retreat(const Pose& current,const Pose& hover,double now){
  from_=hover;to_=current;began_=now-2.2;active_=true;retreat_=true;
 }
 Pose sample(double now){
  double elapsed=std::max(0.,now-began_);double amount=0;
  if(elapsed<2.)amount=elapsed/2.;else if(elapsed<2.2)amount=1.;else amount=std::max(0.,1.-(elapsed-2.2)/2.);
  Pose value{};for(size_t i=0;i<value.size();++i)value[i]=from_[i]+(to_[i]-from_[i])*amount;
  if(elapsed>=4.2)active_=false;
  return value;
 }
 bool active()const{return active_;}
private:Pose from_{},to_{};double began_=0;bool active_=false,retreat_=false;
};
}
