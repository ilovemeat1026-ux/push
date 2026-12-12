#include "../native/visual_calibration_logic.hpp"
#include <cassert>
int main(){
 using namespace visual_calibration;
 VisionWait w;assert(w.update(0,true)==VisionDecision::Continue);
 assert(w.update(1,false)==VisionDecision::Hold);
 assert(w.update(1.4,true)==VisionDecision::Hold);
 assert(w.update(1.61,true)==VisionDecision::Continue);
 assert(w.update(2,false)==VisionDecision::Hold);
 assert(w.update(4,false)==VisionDecision::Abort);
 VisionWait no_recovery;assert(no_recovery.update(0,false)==VisionDecision::Hold);
 assert(no_recovery.update(.5,true)==VisionDecision::Hold);
 assert(no_recovery.update(.6,false)==VisionDecision::Hold);
 assert(no_recovery.update(.7,true)==VisionDecision::Hold);
 assert(no_recovery.update(.91,true)==VisionDecision::Continue);
 VisionWait budget;double t=0;
 for(int i=0;i<4;++i){assert(budget.update(t,false)==VisionDecision::Hold);assert(budget.update(t+1.,true)==VisionDecision::Hold);assert(budget.update(t+1.21,true)==VisionDecision::Continue);t+=1.3;}
 assert(budget.update(t,false)==VisionDecision::Hold);assert(budget.update(t+.2,false)==VisionDecision::Abort);
 // Simulated trial: a pause may not advance the schedule or commanded offset.
 VisionWait gate;Schedule schedule;double progress=3.;auto before=schedule.at(progress);
 for(int i=0;i<10;++i){if(gate.update(i*.1,false)==VisionDecision::Continue)progress+=.1;}
 assert(schedule.at(progress).offset==before.offset);
}
