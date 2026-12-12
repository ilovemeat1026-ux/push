#include "../native/smooth_acquire.hpp"
#include <cassert>
#include <cmath>
int main(){
 using namespace smooth_acquire;assert(duration==4.);assert(weight(-1)==0);assert(weight(0)==0);assert(weight(1)==1);assert(weight(2)==1);
 double previous=weight(0),dt=.001;
 for(int i=1;i<=4000;++i){double w=weight(i*dt/duration);assert(w>=previous&&w<=1);assert((w-previous)/dt<=.375001);previous=w;}
 assert(weight(.0001)/(.0001*duration)<.001);
 assert((1.-weight(.9999))/(.0001*duration)<.001);
}
