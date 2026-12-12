#pragma once
#include <pthread.h>
#include <sched.h>
#include <cstring>
#include <stdexcept>
#include <string>
namespace calibration_scheduling {
// Called only on the control thread AFTER camera/telemetry/DDS workers exist.
// Those workers keep their normal scheduling policy.
class ControlPriority {
 int previous_policy_=SCHED_OTHER;sched_param previous_{};bool changed_=false;
 public:
 explicit ControlPriority(){
  int error=pthread_getschedparam(pthread_self(),&previous_policy_,&previous_);
  if(error)throw std::runtime_error(std::string("读取线程调度失败：")+std::strerror(error));
  sched_param requested{};requested.sched_priority=10;
  error=pthread_setschedparam(pthread_self(),SCHED_RR,&requested);
  if(error)throw std::runtime_error(std::string("无法设置控制线程SCHED_RR优先级10：")+std::strerror(error)+
   "。未接管。请现场执行 sudo setcap cap_sys_nice+ep /home/lxy/GuideBot_visual_calibration_01/build/right_arm_visual_calibration ，再运行--timing-probe无动作测试。");
  changed_=true;
  int policy=0;sched_param actual{};
  error=pthread_getschedparam(pthread_self(),&policy,&actual);
  if(error||policy!=SCHED_RR||actual.sched_priority!=10){
   pthread_setschedparam(pthread_self(),previous_policy_,&previous_);changed_=false;
   throw std::runtime_error("控制线程调度复核失败，未接管");
  }
 }
 ~ControlPriority(){if(changed_)pthread_setschedparam(pthread_self(),previous_policy_,&previous_);}
 ControlPriority(const ControlPriority&)=delete;ControlPriority& operator=(const ControlPriority&)=delete;
};
}
