#include "base_policy.hpp"
#include "live_approach.hpp"
#include <cassert>
#include <limits>
int main(){
 using namespace live_approach;
 validate_request(1.5,0,0);
 bool rejected=false;try{validate_request(1.51,0,0);}catch(...){rejected=true;}assert(rejected);
 rejected=false;try{validate_request(.8,.1,0);}catch(...){rejected=true;}assert(rejected);
 assert(valid(10,9.99,9.9,true,1.2,.1));
 assert(valid(10,9.99,9.3,true,1.2,.1)); // bounded target dropout while camera is live
 assert(!valid(10,9.99,9.1,true,1.2,.1));
 assert(!valid(10,9.5,9.9,true,1.2,.1));
 assert(!valid(10,9.99,9.9,false,1.2,.1));
 assert(!valid(10,9.99,9.9,true,1.2,.21));
 assert(!valid(10,9.99,9.9,true,.30,0));
 assert(!valid(10,9.99,9.9,true,std::numeric_limits<double>::quiet_NaN(),0));
 // Starting at1.4m: no periodic brake after10cm,30cm or60cm.
 for(double distance:{.1,.2,.3,.4,.5,.6})assert(!brake(1.4-distance,.25));
 assert(brake(.60,.25));assert(brake(.52,.05));
}
