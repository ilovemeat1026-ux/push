#include "../native/visual_calibration_logic.hpp"
#include <cassert>
#include <cmath>
int main(){
 using namespace visual_calibration;VisionGate v;
 assert(!v.ready(0));v.update(1,true);assert(v.ready(1.1));assert(!v.ready(1.5));v.update(2,false);assert(!v.ready(2.01));
 Schedule s;double last=0;int lastslot=-1;
 for(int i=0;i<=38500;++i){auto p=s.at(i*.001);assert(std::isfinite(p.offset));assert(p.offset>=0&&p.offset<=.04000001);assert(p.slot==-1||p.slot==5||p.slot==6||p.slot==8);
  if(p.slot==lastslot)assert(std::abs(p.offset-last)<=.00001001);
  else assert(std::abs(last)<.000011&&std::abs(p.offset)<.000011);
  last=p.offset;lastslot=p.slot;
 }
 assert(s.at(38.5).done);assert(s.at(9).offset==.04);assert(s.at(13).offset==0);
}
