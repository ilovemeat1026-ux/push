// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
using Clock=std::chrono::steady_clock;
using LowState=unitree_hg::msg::dds_::LowState_;
using LowCmd=unitree_hg::msg::dds_::LowCmd_;
constexpr std::array<int,10> joints{{15,16,17,18,19,22,23,24,25,26}};
constexpr int shoulder_slot=5;
constexpr double delta=-.55; // Shoulder: -31.51 degrees, observation stage 02.
constexpr int elbow_slot=8;
constexpr double elbow_delta=.40; // Elbow: +22.92 degrees.
const std::array<double,10> lower{{-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-3.0892,-2.2515,-2.618,-1.0472,-1.97222}};
const std::array<double,10> upper{{2.6704,2.2515,2.618,2.0944,1.97222,2.6704,1.5882,2.618,2.0944,1.97222}};
struct Sample{std::array<double,10> q{};double leg=0,gyro=0,arm_speed=0,tilt=0;bool finite=true,received=false;unsigned keys=0;Clock::time_point time{};};
std::mutex mutex; Sample latest; volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void receive(const void* raw){
 auto& msg=*static_cast<const LowState*>(raw);Sample s;s.received=true;s.time=Clock::now();
 for(size_t i=0;i<joints.size();++i){auto& m=msg.motor_state()[joints[i]];s.q[i]=m.q();s.finite=s.finite&&std::isfinite(m.q())&&std::isfinite(m.dq());s.arm_speed=std::max(s.arm_speed,std::abs(double(m.dq())));}
 for(int i=0;i<12;++i){double v=msg.motor_state()[i].dq();s.finite=s.finite&&std::isfinite(v);s.leg=std::max(s.leg,std::abs(v));}
 for(auto v:msg.imu_state().gyroscope()){s.finite=s.finite&&std::isfinite(v);s.gyro=std::max(s.gyro,std::abs(double(v)));}
 for(int i=0;i<2;++i){double v=msg.imu_state().rpy()[i];s.finite=s.finite&&std::isfinite(v);s.tilt=std::max(s.tilt,std::abs(v));}
 uint16_t keys=0;std::memcpy(&keys,&msg.wireless_remote()[2],2);s.keys=keys;
 std::lock_guard<std::mutex> lock(mutex);latest=s;
}
Sample sample(){std::lock_guard<std::mutex> lock(mutex);return latest;}
std::string fault(const Sample& s,const std::array<double,10>& target,Clock::time_point now){
 if(interrupted)return "operator interrupted";
 if(!s.received||now-s.time>std::chrono::milliseconds(200))return "lowstate absent or stale";
 if(!s.finite)return "nonfinite state";
 if((s.keys&1)&&(s.keys&16))return "remote R1+R2 stop";
 if(s.leg>=.18||s.gyro>=.15||s.tilt>=.35)return "base is moving or tilted";
 if(s.arm_speed>=1.)return "arm velocity too high";
 for(size_t i=0;i<joints.size();++i){
  if(!std::isfinite(target[i])||target[i]<lower[i]||target[i]>upper[i])return "joint target outside model limits";
  if(std::abs(s.q[i]-target[i])>.15)return "arm tracking deviation";
 }
 return "";
}
void publish(unitree::robot::ChannelPublisher<LowCmd>& pub,LowCmd& cmd,const std::array<double,10>& q,double weight){
 for(size_t i=0;i<joints.size();++i){auto& m=cmd.motor_cmd()[joints[i]];m.q(q[i]);m.dq(0);m.kp(60);m.kd(1.5);m.tau(0);}
 // Unverified wrist pitch/yaw, waist and legs keep zero gains/torque.
 cmd.motor_cmd()[29].q(weight);pub.Write(cmd);
}
bool motion_confirmed(double observed,double requested){
 if(!std::isfinite(observed)||!std::isfinite(requested)||requested==0)return false;
 double ratio=observed/requested;return ratio>=.5&&ratio<=1.5;
}
int self_test(){
 Sample s;s.received=true;s.time=Clock::now();std::array<double,10> q{};
 auto require=[](bool v){if(!v)throw std::runtime_error("self-test failure");};
 require(fault(s,q,s.time).empty());s.leg=.18;require(!fault(s,q,s.time).empty());s.leg=0;
 require(!fault(s,q,s.time+std::chrono::seconds(1)).empty());s.keys=17;require(!fault(s,q,s.time).empty());s.keys=0;
 q[8]=.16;require(!fault(s,q,s.time).empty());q[8]=0;s.gyro=.15;require(!fault(s,q,s.time).empty());s.gyro=0;
 q[8]=3;require(!fault(s,q,s.time).empty());q[8]=0;s.finite=false;require(!fault(s,q,s.time).empty());
 require(!motion_confirmed(0,delta));require(!motion_confirmed(-delta,delta));require(!motion_confirmed(delta*2,delta));require(motion_confirmed(delta*.9,delta));
 require(motion_confirmed(.37,elbow_delta));require(!motion_confirmed(-.37,elbow_delta));require(!motion_confirmed(0,elbow_delta));
 require(shoulder_slot==5&&joints[shoulder_slot]==22&&std::abs(delta)<=.55&&joints[elbow_slot]==25&&elbow_delta<=.40);
 std::cout<<"Offline checks passed: state freshness, base motion, remote stop, tracking, limits, finite state, joint mapping. No DDS initialized.\n";return 0;
}
int main(int argc,char** argv){
 if(argc==2&&(std::string(argv[1])=="--check"||std::string(argv[1])=="--self-test"))return self_test();
 if(argc!=1){std::cerr<<"Only --check or no arguments supported\n";return 2;}
 std::cout<<"右臂组合测试：第二档：先右肩前抬约31.5度，再右肘弯曲约23度，停留后依次返回。\n"
 <<"仅空载测试，不接触物体；手可能仍在相机视野外。\n"
 <<"接管期间左臂保持启动姿态。四个未核实腕轴、腰和腿不发送位置控制。\n"
 <<"请保持原地站立，不操作行走摇杆；Ctrl+C取消。\n输入 RUN 并回车才开始："<<std::flush;
 std::string answer;if(!std::getline(std::cin,answer)||answer!="RUN")return 0;
 std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);
 try{
  ControllerLock controller_lock;
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  auto deadline=Clock::now()+std::chrono::seconds(6);auto quiet=Clock::time_point{};
  while(Clock::now()<deadline&&!interrupted){auto s=sample();if(fault(s,s.q,Clock::now()).empty()&&s.arm_speed<.12){if(quiet==Clock::time_point{})quiet=Clock::now();if(Clock::now()-quiet>=std::chrono::milliseconds(600))break;}else quiet={};std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  Sample initial=sample();if(quiet==Clock::time_point{}||Clock::now()-quiet<std::chrono::milliseconds(600)||!fault(initial,initial.q,Clock::now()).empty())throw std::runtime_error("robot did not remain stationary; no control started");
  auto start=initial.q,raised=start,target=start;raised[shoulder_slot]+=delta;target=raised;target[elbow_slot]+=elbow_delta;
  for(size_t i=0;i<joints.size();++i)if(target[i]>upper[i]||target[i]<lower[i])throw std::runtime_error("combination target outside model limits; no control started");
  unitree::robot::ChannelPublisher<LowCmd> pub("rt/arm_sdk");pub.InitChannel();LowCmd cmd{};
  for(auto& m:cmd.motor_cmd()){m.q(0);m.dq(0);m.kp(0);m.kd(0);m.tau(0);}
  std::array<double,10> commanded=start;double weight=0;bool healthy=true;bool guard_failed=false;
  double peak_delta=0;bool movement_verified=false;
  const double degrees=180./3.141592653589793;
  std::cout<<"[MEASURE] 初始右肩="<<start[shoulder_slot]<<" rad；目标="<<target[shoulder_slot]
           <<" rad；计划变化="<<delta*degrees<<" 度"<<std::endl;
  std::cout<<"[MEASURE] 初始右肘="<<start[elbow_slot]<<" rad；目标="<<target[elbow_slot]
           <<" rad；计划变化="<<elbow_delta*degrees<<" 度"<<std::endl;
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began;
   while(true){auto now=Clock::now();double t=std::min(1.,std::chrono::duration<double>(now-began).count()/duration);
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now);
    if(now-wake>std::chrono::milliseconds(50))reason="control loop delayed";
    if(!reason.empty()){std::cerr<<"STOP: "<<reason<<std::endl;healthy=false;guard_failed=true;return false;}
    next(t);publish(pub,cmd,commanded,weight);if(t>=1){
     std::cout<<"[MEASURE] 右肩实测="<<measured.q[shoulder_slot]<<" rad；相对初始="
              <<actual_delta*degrees<<" 度；命令="<<commanded[shoulder_slot]<<" rad"<<std::endl;
     std::cout<<"[MEASURE] 右肘实测="<<measured.q[elbow_slot]<<" rad；相对初始="
              <<(measured.q[elbow_slot]-start[elbow_slot])*degrees<<" 度；命令="<<commanded[elbow_slot]<<" rad"<<std::endl;
     return true;
    }
    wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);
   }
  };
  auto move=[&](const char* name,const std::array<double,10>& to,double duration){
   auto from=commanded;
   return phase(name,duration,[&](double t){for(size_t i=0;i<joints.size();++i)commanded[i]=from[i]+(to[i]-from[i])*t;});
  };
  try{
   bool shoulder_ready=false, elbow_ready=false;
   if(phase("[1/7] 渐进接管，保持原姿态",2.,[&](double t){weight=t;})&&
      move("[2/7] 右肩缓慢前抬约31.5度",raised,6.)){
    double measured_shoulder=sample().q[shoulder_slot]-start[shoulder_slot];
    shoulder_ready=motion_confirmed(measured_shoulder,delta);
    if(!shoulder_ready){std::cout<<"肩部未达到实测确认门槛，不继续屈肘。"<<std::endl;healthy=false;}
    if(shoulder_ready&&move("[3/7] 保持右肩，右肘缓慢弯曲约23度",target,5.)){
     elbow_ready=true;
     if(phase("[4/7] CAMERA_HOLD 停留5秒，请观察手的位置",5.,[&](double){commanded=target;})){
      auto held_pose=sample();
      double shoulder_change=held_pose.q[shoulder_slot]-start[shoulder_slot];
      double elbow_change=held_pose.q[elbow_slot]-start[elbow_slot];
      movement_verified=motion_confirmed(shoulder_change,delta)&&motion_confirmed(elbow_change,elbow_delta);
      std::cout<<"[RESULT] 停留末右肩变化="<<shoulder_change*degrees<<" 度；右肘变化="<<elbow_change*degrees
               <<" 度；"<<(movement_verified?"肩肘均有实测运动":"肩肘未同时通过运动确认")<<std::endl;
      if(!movement_verified)healthy=false;
     }
    }
    // A measured-response failure permits bounded return; a state/stop guard failure does not.
    bool guard_ok=!guard_failed&&fault(sample(),commanded,Clock::now()).empty();
    if(guard_ok){
     if(elbow_ready||std::abs(commanded[elbow_slot]-start[elbow_slot])>.001)
      guard_ok=move("[5/7] 保持右肩，右肘返回",raised,5.);
     if(guard_ok&&move("[6/7] 右肩返回启动姿态",start,6.)){
      auto returned=sample();double shoulder_error=returned.q[shoulder_slot]-start[shoulder_slot];
      double elbow_error=returned.q[elbow_slot]-start[elbow_slot];
      std::cout<<"[RESULT] 返回误差：右肩="<<shoulder_error*degrees<<" 度；右肘="<<elbow_error*degrees<<" 度"<<std::endl;
      if(healthy&&movement_verified&&std::abs(shoulder_error)<=.04&&std::abs(elbow_error)<=.04)
       std::cout<<"已确认肩肘组合运动并返回；不代表按钮可达或按压成功。"<<std::endl;
      else {healthy=false;std::cout<<"未通过完整组合确认，请保留日志，不自动增加幅度。"<<std::endl;}
     }
    }
   }
  }catch(...){publish(pub,cmd,commanded,0);throw;}
  // On guard failure/cancel: do not continue the outward or return trajectory.
  // Fade ownership at the freshest measured pose; native standing resumes ownership.
  std::cout<<"[7/7] 释放上肢控制"<<std::endl;
  auto release=sample();auto held=(release.received&&Clock::now()-release.time<std::chrono::milliseconds(200)&&release.finite)?release.q:commanded;
  double from=weight;for(int i=0;i<100;++i){publish(pub,cmd,held,from*(1.-(i+1)/100.));std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  publish(pub,cmd,held,0);std::cout<<"已释放。"<<std::endl;return healthy?0:1;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
