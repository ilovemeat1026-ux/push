#pragma once
#include <array>
#include <vector>
#include <cmath>
#include <stdexcept>
namespace servo_step_policy {
using Pose=std::array<double,10>;
inline Pose candidate(const Pose& commanded,const Pose& start,const std::vector<double>& dq,
                      double age,long long frame,long long previous,bool calibration,bool contact,
                      const Pose& hover,double contact_seconds){
 if(!std::isfinite(age)||age<0||age>.5||frame<=previous)throw std::runtime_error("stale or repeated visual frame");
 if(dq.size()!=3)throw std::runtime_error("expected 3 joint deltas");
 Pose target=commanded;const std::array<int,3> slots{{5,6,8}};double limit=calibration?.01:.005;
 for(size_t i=0;i<3;++i){if(!std::isfinite(dq[i])||std::abs(dq[i])>limit+1e-9)throw std::runtime_error("servo joint step exceeds limit");target[slots[i]]+=dq[i];}
 double shoulder=target[5]-start[5],roll=target[6]-start[6],elbow=target[8]-start[8];
 if(!std::isfinite(shoulder)||!std::isfinite(roll)||!std::isfinite(elbow)||shoulder<-.70||shoulder>0||elbow<0||elbow>.50||roll<-.04||roll>.08)throw std::runtime_error("servo joint envelope reached");
 if(contact){
  if(!std::isfinite(contact_seconds)||contact_seconds<0||contact_seconds>8)throw std::runtime_error("contact time limit reached");
  for(int i:slots)if(!std::isfinite(hover[i])||std::abs(target[i]-hover[i])>.015)throw std::runtime_error("contact joint travel limit reached");
 }
 return target;
}
inline Pose local_candidate(const Pose& commanded,const Pose& center,const std::vector<double>& dq,
                            double age,long long frame,long long previous,bool calibration,bool contact,
                            const Pose& hover,double contact_seconds){
 // Reuse all freshness, step and contact checks, with a neutral origin that lies inside the legacy envelope.
 Pose neutral=commanded;neutral[5]+=.55;neutral[8]-=.4;
 auto target=candidate(commanded,neutral,dq,age,frame,previous,calibration,contact,hover,contact_seconds);
 for(int slot:{5,6,8})if(!std::isfinite(center[slot])||std::abs(target[slot]-center[slot])>.08)throw std::runtime_error("working pose local servo envelope reached");
 return target;
}
}
