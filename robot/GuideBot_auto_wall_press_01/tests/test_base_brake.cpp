#include "base_policy.hpp"
#include <cassert>
#include <limits>
int main(){
 using namespace base_policy;
 assert(!brake_turn(.05236,.05236,.005));
 assert(!brake_turn(.043,.05236,.19));assert(brake_turn(.020,.05236,.19));
 assert(!brake_turn(-.043,-.05236,.19));assert(brake_turn(-.020,-.05236,.19));
 assert(brake_turn(-.01,.05236,0)); // crossed target: stop, never reverse
 assert(brake_turn(.01,-.05236,0));
 assert(turn_brake_margin(.25)>=turn_brake_margin(.1));assert(turn_brake_margin(.50)<=.024);validate_turn_test(.35,.12);
 assert(turn_progress(.05236,.025,.015));assert(turn_progress(-.05236,-.025,.015));
 assert(!turn_progress(.05236,-.025,.015));assert(!turn_progress(.05236,.001,.015));
 assert(!turn_progress(.05236,.025,.04001));assert(!turn_progress(.05236,.10,.015));
 assert(extend_visual_stop(true,false,true,0,.02,.1,.5,.01));
 assert(!extend_visual_stop(true,true,true,0,.02,.1,.5,.01));
 assert(!extend_visual_stop(true,false,false,0,.02,.1,.5,.01));
 assert(!extend_visual_stop(true,false,true,1,.02,.1,.5,.01));
 assert(!extend_visual_stop(true,false,true,0,.121,.1,.5,.01));
 assert(!extend_visual_stop(true,false,true,0,.02,.51,.5,.01));
 assert(!extend_visual_stop(false,false,true,0,.02,.1,.5,.01));
 assert(!extend_visual_stop(true,false,true,0,.02,.1,.5,.076));
 assert(!turn_progress(.05,std::numeric_limits<double>::quiet_NaN(),0));
 assert(allowed_fsm(801));validate(.30,0,0);validate(0,0,.05235);
}
