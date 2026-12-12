#include "../native/arm_preset_plan.hpp"
#include "../native/preset_replay_timing.hpp"
#include <cassert>
#include <iostream>
int main(int argc,char**argv){
 for(double d:{0.,.001,.01,.04,.08}){double duration=preset_replay_timing::duration(d);assert(duration>=.35);assert(d/duration<=.0700001);assert(duration<=std::max(1.5,d/.04));}
 bool reject=false;try{preset_replay_timing::duration(NAN);}catch(...){reject=true;}assert(reject);
 if(argc==2){auto p=arm_preset::load(argv[1]);auto route=arm_preset::expand(p);double before=2,after=2;size_t count=0;
  for(size_t i=1;i<route.size();++i){double d=wall_130_motion::difference(route[i-1],route[i]);if(d<1e-6)continue;before+=std::max(1.5,d/.04)+.3;after+=preset_replay_timing::duration(d)+.3;count++;}
  std::cout<<"Same path segments="<<count<<" original_nominal_s="<<before<<" faster_nominal_s="<<after<<" (not including readiness or balance waits)\n";
 }
 std::cout<<"Speed cap, timing floor, invalid input rejection passed; no DDS.\n";
}
