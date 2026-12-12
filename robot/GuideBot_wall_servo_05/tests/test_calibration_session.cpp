#include "calibration_session.hpp"
#include <cassert>
int main(){visual_step::Packet p{1.,1,5,{0,0,0}};assert(!calibration_session::accept(p,1.1,0,false));assert(calibration_session::accept(p,1.1,0,true));assert(!calibration_session::accept(p,2.,0,true));p.dq[0]=.01;assert(!calibration_session::accept(p,1.1,0,true));p.dq[0]=0;p.kind=1;assert(!calibration_session::accept(p,1.1,0,true));}
