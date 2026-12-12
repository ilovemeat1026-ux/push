#include "../native/acquire_settle.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
int main(){
 using acquire_guard::Decision;
 acquire_guard::Settling transient;
 assert(transient.update(0.,.10,.0117)==Decision::Continue);
 assert(transient.update(.01,.191986,.0117)==Decision::Hold);
 assert(transient.update(.02,.10,.0117)==Decision::Hold);
 assert(transient.update(.23,.10,.0117)==Decision::Continue);
 acquire_guard::Settling moving;assert(moving.update(0.,.20,.01)==Decision::Hold);assert(moving.update(3.01,.20,.01)==Decision::Abort);
 acquire_guard::Settling hard;assert(hard.update(0.,.25,.01)==Decision::Abort);
 acquire_guard::Settling gyro;assert(gyro.update(0.,.19,.15)==Decision::Abort);
 acquire_guard::Settling interrupted;double progress=0,previous=0;bool held=false;
 for(int i=0;i<100;++i){double now=i*.01,leg=(i>=20&&i<=30)?.191986:.10;auto d=interrupted.update(now,leg,.01);assert(d!=Decision::Abort);
  double before=progress;
  if(d==Decision::Continue){if(!held)progress+=now-previous;held=false;}else{held=true;assert(progress==before);}
  assert(progress-before<=.010001);previous=now;
 }
 assert(progress<.75&&progress>.60);
 std::cout<<"Balance-pause regression: recorded transient waits/resumes, sustained/hard/gyro movement aborts, progress freezes without catch-up jump. No DDS.\n";
}
