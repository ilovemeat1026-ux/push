#include "../native/servo_recovery_policy.hpp"
#include <cassert>
int main(){
 using visual_calibration::VisionDecision;servo_recovery::Gate g;
 assert(g.update(0,true)==VisionDecision::Continue);
 assert(g.update(.1,false)==VisionDecision::Hold);
 assert(g.update(60,false)==VisionDecision::Hold); // A long visual outage must not request ownership release.
 assert(g.update(60.1,true)==VisionDecision::Hold);
 assert(g.update(60.31,true)==VisionDecision::Continue);
 assert(g.update(60.4,false)==VisionDecision::Hold);
 assert(g.update(60.5,true)==VisionDecision::Hold);
 assert(g.update(60.6,false)==VisionDecision::Hold); // False samples reset the recovery window.
 assert(g.update(60.7,true)==VisionDecision::Hold);
 assert(g.update(60.91,true)==VisionDecision::Continue);
}
