#include "../native/visual_calibration_logic.hpp"
#include <cassert>
int main(){
 using visual_calibration::control_gap_healthy;
 // Thousands of slightly late 3ms cycles must not accumulate into a false 50ms gap.
 double scheduled=0,actual=0;
 for(int i=0;i<2000;++i){double previous=actual;actual+=.003;scheduled+=.002;assert(control_gap_healthy(actual-previous));}
 assert(actual-scheduled>.05);
 assert(control_gap_healthy(.049));assert(control_gap_healthy(.050));assert(!control_gap_healthy(.051));
 assert(!control_gap_healthy(-.001));assert(!control_gap_healthy(NAN));
}
