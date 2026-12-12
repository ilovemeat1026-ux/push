#include "../native/visual_step_packet.hpp"
#include <cassert>
int main(){
 using namespace visual_step;std::array<double,10> q{};q[5]=-.9;q[6]=-.1;q[8]=.2;auto center=q;std::array<double,10> out{};std::string error;
 Packet p{10.,1,1,{.01,.01,.01}};assert(candidate(p,10.1,0,q,center,out,error));
 for(int i:{0,1,2,3,4,7,9})assert(out[i]==q[i]);
 assert(!candidate(p,10.5,0,q,center,out,error));assert(!candidate(p,10.1,1,q,center,out,error));
 p.dq[0]=.031;assert(!candidate(p,10.1,0,q,center,out,error));p.dq[0]=NAN;assert(!candidate(p,10.1,0,q,center,out,error));
 p.dq[0]=.02;q[5]=center[5]+.34;assert(!candidate(p,10.1,0,q,center,out,error));
 q=center;p.dq[0]=0;p.dq[2]=-.03;assert(!candidate(p,10.1,0,q,center,out,error));
}
