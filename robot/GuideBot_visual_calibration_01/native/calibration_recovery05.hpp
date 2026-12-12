#pragma once
#include "visual_calibration_logic.hpp"
namespace calibration_recovery05 {
// Visual loss suspends automatic motion, not upper-body ownership.
// Hardware/state faults are checked separately before entering this gate.
struct Gate {
 bool waiting=false;double valid_since=-1;
 visual_calibration::VisionDecision update(double now,bool valid){
  if(!std::isfinite(now)||!valid){waiting=true;valid_since=-1;return visual_calibration::VisionDecision::Hold;}
  if(!waiting)return visual_calibration::VisionDecision::Continue;
  if(valid_since<0)valid_since=now;
  if(now-valid_since<.2)return visual_calibration::VisionDecision::Hold;
  waiting=false;valid_since=-1;return visual_calibration::VisionDecision::Continue;
 }
};
}
