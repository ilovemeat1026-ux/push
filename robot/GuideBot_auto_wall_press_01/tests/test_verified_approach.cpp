#include "../verified_approach.hpp"
#include <cassert>
int main(){using namespace verified_approach;Goal g{.5,.025,.797,.306,.297,.281};g.validate(0,true);assert(g.live_valid(10,10,9.9,true,.697,.206,.1,.1,0));assert(!g.live_valid(10,10,9.7,true,.797,.306,0,0,0));assert(!g.live_valid(10,10,9.9,true,.5,.025,0,0,0));assert(g.arrived(.51,.03));assert(g.remaining(.6,.125,0)>0);assert(dropout_reason("target_lost,depth_out_of_range"));assert(!dropout_reason("camera_frame_stale"));bool bad=false;try{g.validate(0,false);}catch(...){bad=true;}assert(bad);}
