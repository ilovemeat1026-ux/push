#include "../native/hold_policy.hpp"
#include <cassert>
#include <iostream>
int main(){
 assert(hold_policy::done(1.,true,false,false));
 for(double elapsed:{0.,1.,2.,10.,1000.})assert(!hold_policy::done(elapsed,true,false,true));
 assert(hold_policy::done(.1,true,true,true));
 assert(hold_policy::done(1.,false,false,true));
 assert(!hold_policy::done(.5,false,false,true));
 std::cout<<"Hold policy: continuous manual phase survives timeout, r finishes, acquisition/return remain finite. No DDS.\n";
}
