// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include "wall_4dof_logic.hpp"
#include "hold_policy.hpp"
#include "arm_preset_plan.hpp"
#include "wall_130_raise_plan.hpp"
#include "wall_130_motion.hpp"
#include <vector>
#include "acquire_settle.hpp"
#include <termios.h>
#include <poll.h>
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
#include <sys/prctl.h>
#include <unistd.h>
using Clock=std::chrono::steady_clock;
using LowState=unitree_hg::msg::dds_::LowState_;
using LowCmd=unitree_hg::msg::dds_::LowCmd_;
constexpr std::array<int,10> joints{{15,16,17,18,19,22,23,24,25,26}};
constexpr int shoulder_slot=5;
constexpr double delta=-.55; // Shoulder: -31.51 degrees, observation stage 02.
constexpr int elbow_slot=8;
constexpr int yaw_slot=7; // Right shoulder yaw, SDK24; manual small verification steps.
constexpr int roll_slot=6; // Right shoulder roll, SDK index23; manual side steps only.
constexpr double elbow_delta=.40; // Elbow: +22.92 degrees.
const std::array<double,10> lower{{-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-3.0892,-2.2515,-2.618,-1.0472,-1.97222}};
const std::array<double,10> upper{{2.6704,2.2515,2.618,2.0944,1.97222,2.6704,1.5882,2.618,2.0944,1.97222}};
struct Sample{std::array<double,10> q{},tau{};double leg=0,gyro=0,arm_speed=0,tilt=0;int leg_index=-1;bool finite=true,received=false;unsigned keys=0;int mode_pr=0;Clock::time_point time{};};
struct PassiveStats{unsigned count=0,leg_hits=0,gyro_hits=0,tilt_hits=0;double leg_max=0,gyro_max=0,tilt_max=0;};
PassiveStats stats;
std::mutex mutex; Sample latest; volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void receive(const void* raw){
 auto& msg=*static_cast<const LowState*>(raw);Sample s;s.mode_pr=msg.mode_pr();s.received=true;s.time=Clock::now();
 for(size_t i=0;i<joints.size();++i){auto& m=msg.motor_state()[joints[i]];s.q[i]=m.q();s.tau[i]=m.tau_est();s.finite=s.finite&&std::isfinite(m.q())&&std::isfinite(m.dq());s.arm_speed=std::max(s.arm_speed,std::abs(double(m.dq())));}
 for(int i=0;i<12;++i){double v=msg.motor_state()[i].dq();s.finite=s.finite&&std::isfinite(v);if(std::abs(v)>s.leg){s.leg=std::abs(v);s.leg_index=i;}}
 for(auto v:msg.imu_state().gyroscope()){s.finite=s.finite&&std::isfinite(v);s.gyro=std::max(s.gyro,std::abs(double(v)));}
 for(int i=0;i<2;++i){double v=msg.imu_state().rpy()[i];s.finite=s.finite&&std::isfinite(v);s.tilt=std::max(s.tilt,std::abs(v));}
 uint16_t keys=0;std::memcpy(&keys,&msg.wireless_remote()[2],2);s.keys=keys;
 std::lock_guard<std::mutex> lock(mutex);latest=s;
 ++stats.count;stats.leg_hits+=(s.leg>=.18);stats.gyro_hits+=(s.gyro>=.15);stats.tilt_hits+=(s.tilt>=.35);
 stats.leg_max=std::max(stats.leg_max,s.leg);stats.gyro_max=std::max(stats.gyro_max,s.gyro);stats.tilt_max=std::max(stats.tilt_max,s.tilt);
}
Sample sample(){std::lock_guard<std::mutex> lock(mutex);return latest;}
std::string fault(const Sample& s,const std::array<double,10>& target,Clock::time_point now,bool acquisition=false){
 if(interrupted)return "operator interrupted";
 if(!s.received||now-s.time>std::chrono::milliseconds(200))return "lowstate absent or stale";
 if(!s.finite)return "nonfinite state";
 if(s.mode_pr!=0)return "unsupported motor mode; PR required";
 if((s.keys&1)&&(s.keys&16))return "remote R1+R2 stop";
 if(s.leg>=(acquisition?.25:.18))return "leg joint speed reached limit";
 if(s.gyro>=.15)return "body angular speed reached limit";
 if(s.tilt>=.35)return "body roll/pitch reached limit";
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
 s.finite=true;s.leg=.191244;require(!fault(s,q,s.time).empty());require(fault(s,q,s.time,true).empty());
 s.leg=.25;require(!fault(s,q,s.time,true).empty());s.leg=.191244;s.gyro=.15;require(!fault(s,q,s.time,true).empty());s.gyro=0;
 acquire_guard::Settling settling;
 require(settling.update(0,.191244,.018)==acquire_guard::Decision::Hold);
 require(settling.update(.01,.10,.018)==acquire_guard::Decision::Hold);
 require(settling.update(.22,.10,.018)==acquire_guard::Decision::Continue);
 acquire_guard::Settling persistent;require(persistent.update(0,.19,.01)==acquire_guard::Decision::Hold);
 require(persistent.update(3.01,.19,.01)==acquire_guard::Decision::Abort);
 acquire_guard::Settling severe;require(severe.update(0,.25,.01)==acquire_guard::Decision::Abort);
 require(plan_jog("u",-.55,.40).move);require(plan_jog("b",-.55,.40).move);
 require(!plan_jog("u",-130.*3.141592653589793/180.,.4).move);require(!plan_jog("d",0,.4).move);
 require(!plan_jog("b",-.55,110.*3.141592653589793/180.-.77).move);require(!plan_jog("s",-.55,10.*3.141592653589793/180.-.77).move);
 require(!plan_jog("press",-.55,.4).move);
 require(plan_jog("i",-.55,.4,0).move);require(plan_jog("o",-.55,.4,0).move);
 require(!plan_jog("i",-.55,.4,20.*3.141592653589793/180.).move);require(!plan_jog("o",-.55,.4,-5.*3.141592653589793/180.).move);
 require(joints[roll_slot]==23&&joints[yaw_slot]==24);
 require(plan_jog("u",-1.5,.6).move);require(!plan_jog("a",-1.5,.6).move);
 require(!plan_jog("ARM_PRESS",-1.5,.6).move);require(!plan_jog("u",NAN,.6).move);
 s.leg=0;s.mode_pr=1;require(!fault(s,q,s.time).empty());s.mode_pr=0;

 require(shoulder_slot==5&&joints[shoulder_slot]==22&&std::abs(delta)<=.55&&joints[elbow_slot]==25&&elbow_delta<=.40);
 std::cout<<"Offline checks passed: state freshness, base motion, remote stop, tracking, limits, finite state, joint mapping. No DDS initialized.\n";return 0;
}
int main(int argc,char** argv){
 if(argc==2&&(std::string(argv[1])=="--check"||std::string(argv[1])=="--self-test"))return self_test();
 if(argc==2&&std::string(argv[1])=="--diagnose"){
  std::cout<<"只读采样5秒，不创建动作发布器、不接管上肢。"<<std::endl;
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  std::this_thread::sleep_for(std::chrono::seconds(5));
  PassiveStats report;{std::lock_guard<std::mutex> lock(mutex);report=stats;}
  auto now=sample();
  std::cout<<"[DIAG] samples="<<report.count<<" leg_max="<<report.leg_max<<" leg_hits_0.18="<<report.leg_hits
   <<" gyro_max="<<report.gyro_max<<" gyro_hits_0.15="<<report.gyro_hits<<" tilt_max="<<report.tilt_max
   <<" tilt_hits_0.35="<<report.tilt_hits<<std::endl;
  std::cout<<"[DIAG] current leg="<<now.leg<<" leg_index="<<now.leg_index<<" gyro="<<now.gyro<<" tilt="<<now.tilt<<std::endl;
  return report.count?0:1;
 }
 const bool continuous_hold=argc==2&&std::string(argv[1])=="--hold";
 if(argc!=1&&!continuous_hold){std::cerr<<"Only --check, --diagnose, --hold or no arguments supported\n";return 2;}
 std::cout<<"预备动作记录01：自动慢抬到命令70度预备姿态，"<<(continuous_hold?"持续保持，不按120秒自动退出。\n":"保持120秒后正常收回。\n")
 <<"r正常收回并释放，q/Ctrl+C取消；通信、失稳和关节保护仍停止释放。\n"
 <<"a 100：肩相对启动前抬100度，最大130度；e 90：肘关节屈曲角90度，范围10~110度。\n"
 <<"新增 c 2/c 5：肩侧摆相对起始正向2/5度（模型预测向中间，先核对实机方向）；范围-5~20度。\n"
 <<"新增 w 2/w -2：肩旋转相对起始正/反2度，范围-8~8度；j/k旋转小步。\n"
 <<"角度命令均慢速插值，不会跳到目标；u/d肩、b/s肘小步，h记录，r路径收回，q/Ctrl+C取消释放。\n"
 <<"130度只是软件上限，未验证实机可达；上次高举跟随不足仍可能阻止继续，不绕过保护。\n"
 <<"仅空载、远离墙面，观察是否接近头部、相机或身体；禁止接触物体。左臂保持初始姿态。\n"
 <<"未核实腕轴、腰和腿不发送位置控制。保持原地站立，输入 RUN 并回车才开始："<<std::flush;
 if(!isatty(STDIN_FILENO)){std::cerr<<"必须在现场交互终端运行，未启动。\n";return 2;}
 std::string answer;if(!std::getline(std::cin,answer)||answer!="RUN")return 0;
 std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);std::signal(SIGHUP,signal_stop);std::signal(SIGPIPE,SIG_IGN);
 const pid_t owner_pid=getppid();
 if(owner_pid<=1||prctl(PR_SET_PDEATHSIG,SIGTERM)!=0||getppid()!=owner_pid){std::cerr<<"控制终端进程已结束或无法设置退出处理，未接管。"<<std::endl;return 2;}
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
  std::vector<std::array<double,10>> return_path{start};
  std::array<double,10> commanded=start;double weight=0;bool healthy=true;bool guard_failed=false;
  double peak_delta=0;bool movement_verified=false;bool manual_hold=false,hold_done=false,acquiring=false;
  const double degrees=180./3.141592653589793;
  double trajectory_time=0; // Advance only while the bounded body-settle gate allows motion.
  std::cout<<"[MEASURE] 初始右肩="<<start[shoulder_slot]<<" rad；目标="<<target[shoulder_slot]
           <<" rad；计划变化="<<delta*degrees<<" 度"<<std::endl;
  std::cout<<"[MEASURE] 初始右肘="<<start[elbow_slot]<<" rad；目标="<<target[elbow_slot]
           <<" rad；计划变化="<<elbow_delta*degrees<<" 度"<<std::endl;
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began,previous=began;
   double active_elapsed=0;bool waiting=false;acquire_guard::Settling settling;
   while(true){auto now=Clock::now();double dt=std::chrono::duration<double>(now-previous).count();previous=now;
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now,true);
    auto decision=settling.update(std::chrono::duration<double>(now.time_since_epoch()).count(),measured.leg,measured.gyro);
    if(decision==acquire_guard::Decision::Abort&&reason.empty())reason="body motion did not settle within bounded wait";
    if(now-wake>std::chrono::milliseconds(50))reason="control loop delayed";
    if(!reason.empty()){std::cerr<<"STOP: "<<reason<<"; leg="<<measured.leg<<" (continue_limit=0.18, abort_limit="<<.25<<"), leg_index="<<measured.leg_index
     <<"; gyro="<<measured.gyro<<" (limit=0.15); tilt="<<measured.tilt<<" (limit=0.35)"
     <<"; lowstate_age_ms="<<std::chrono::duration<double,std::milli>(now-measured.time).count()<<std::endl;healthy=false;guard_failed=true;return false;}
    if(decision==acquire_guard::Decision::Hold){
     if(!waiting)std::cout<<"[BALANCE-HOLD] 腿部短暂调整，冻结当前上肢命令与轨迹进度；leg="<<measured.leg<<"，等待低于0.18并持续稳定0.2秒。"<<std::endl;
     waiting=true;publish(pub,cmd,commanded,weight);
     wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);continue;
    }
    if(waiting){std::cout<<"[BALANCE-RESUME] 已稳定，恢复当前阶段。"<<std::endl;waiting=false;dt=0;}
    active_elapsed+=dt;trajectory_time+=dt;double t=std::min(1.,active_elapsed/duration);
    next(t);publish(pub,cmd,commanded,weight);if(hold_policy::done(t,manual_hold,hold_done,continuous_hold)){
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
   acquiring=true;bool acquired=phase("[1/7] 渐进接管，保持原姿态",2.,[&](double t){weight=t;});acquiring=false;
   if(acquired&&move("[2/7] 右肩缓慢前抬约31.5度",raised,6.)){
    double measured_shoulder=sample().q[shoulder_slot]-start[shoulder_slot];
    return_path.push_back(raised);
    shoulder_ready=motion_confirmed(measured_shoulder,delta);
    if(!shoulder_ready){std::cout<<"肩部未达到实测确认门槛，不继续屈肘。"<<std::endl;healthy=false;}
    if(shoulder_ready&&move("[3/7] 保持右肩，右肘缓慢弯曲约23度",target,5.)){
     elbow_ready=true;return_path.push_back(target);
     auto high_path=wall_raise::plan(start,commanded);bool high_ready=true;
     std::cout<<"[RAISE_GOAL] 最终右肩命令="<<high_path.back()[shoulder_slot]<<" rad；右肘命令="<<high_path.back()[elbow_slot]<<" rad；肩相对起始目标=-70度。"<<std::endl;
     for(const auto& waypoint:high_path){
      for(size_t i=0;i<waypoint.size();++i)if(waypoint[i]<lower[i]||waypoint[i]>upper[i])throw std::runtime_error("raise path outside model limits");
      double duration=wall_raise::duration(commanded,waypoint);
      if(!move("[AUTO-RAISE] 分段慢抬到70度预备姿态",waypoint,duration)){high_ready=false;break;}
      return_path.push_back(commanded);
      if(!phase("[AUTO-SETTLE] 检查当前段关节跟随",.3,[&](double){})){high_ready=false;break;}
      auto measured=sample();bool follows=true;
      for(size_t i=0;i<commanded.size();++i){
       double error=measured.q[i]-commanded[i];
       if(std::abs(error)>.10){follows=false;std::cerr<<"[FOLLOW_ERROR] sdk_joint="<<joints[i]<<" command_rad="<<commanded[i]<<" measured_rad="<<measured.q[i]<<" error_deg="<<error*degrees<<" limit_deg="<<.10*degrees<<std::endl;}
      }
      if(!follows){std::cerr<<"当前段关节跟随不足，停止继续抬高，准备沿路径收回。"<<std::endl;healthy=false;high_ready=false;break;}
     }
     if(high_ready){
     manual_hold=true;hold_done=false;
     // Discard characters typed while the arm was still raising. Commands start after the READY prompt.
     tcflush(STDIN_FILENO,TCIFLUSH);
     
     auto mark=[&](const char* kind){auto measured=sample();
      std::cout<<"[POSE] {\"kind\":\""<<kind<<"\",\"sdk_joint_indices\":[15,16,17,18,19,22,23,24,25,26],\"command_q_rad\":[";
      for(size_t i=0;i<commanded.size();++i){if(i)std::cout<<",";std::cout<<commanded[i];}
      std::cout<<"],\"measured_q_rad\":[";for(size_t i=0;i<commanded.size();++i){if(i)std::cout<<",";std::cout<<measured.q[i];}
      std::cout<<"],\"height_measured_m\":null,\"contact_verified\":false}"<<std::endl;
     };
     auto jog_from=commanded,jog_to=commanded,jog_goal=commanded;double jog_began=trajectory_time-2.;bool jog_reported=true;double jog_duration=1.;
     std::cout<<"READY：可输入 a 80、a 100等肩前抬目标（上限130度），或e 60、e 90等屈肘目标（10~110度）；c控制肩侧摆，w控制肩旋转。\n"
              <<"每次一条命令，等STEP_DONE后再发。u/d、b/s小步；h记录、p实测、r收回、q取消。\n"
              <<"没有按压指令。看到指端进入画面后，先h记录；不要继续接近墙面。"<<std::endl;
     if(phase(continuous_hold?"[4/7] CAMERA_HOLD 持续保持与微调，r收回/q取消":"[4/7] CAMERA_HOLD 空载保持与微调，最多120秒",120.,[&](double){
      double now=trajectory_time;double fraction=std::min(1.,(now-jog_began)/jog_duration);
      for(size_t i=0;i<joints.size();++i)commanded[i]=jog_from[i]+(jog_to[i]-jog_from[i])*fraction;
      if(fraction>=1&&!jog_reported){auto measured_now=sample();bool follows=true;
       for(size_t i=0;i<commanded.size();++i)follows=follows&&std::abs(measured_now.q[i]-commanded[i])<=.10;
       std::cout<<"[ANGLE] 肩前抬命令="<<(start[shoulder_slot]-commanded[shoulder_slot])*degrees
                <<"度，实测="<<(start[shoulder_slot]-measured_now.q[shoulder_slot])*degrees
                <<"度；屈肘命令="<<commanded[elbow_slot]*degrees<<"度，实测="<<measured_now.q[elbow_slot]*degrees
                <<"度；肩侧摆偏移="<<(measured_now.q[roll_slot]-start[roll_slot])*degrees<<"度；肩旋转偏移="<<(measured_now.q[yaw_slot]-start[yaw_slot])*degrees<<"度；肩估计力矩="<<measured_now.tau[shoulder_slot]<<" Nm。"<<std::endl;
       if(!follows){healthy=false;hold_done=true;std::cerr<<"[FOLLOW_BLOCK] 本段跟随不足，不继续向目标走，准备按路径收回。"<<std::endl;return;}
       if(wall_130_motion::difference(commanded,jog_goal)>.00001){
        return_path.push_back(commanded);jog_from=commanded;jog_to=wall_130_motion::segment(commanded,jog_goal);
        jog_duration=wall_raise::duration(commanded,jog_to);jog_began=now;return;
       }
       std::cout<<"[STEP_DONE] 本条角度命令已完成，可继续调整；h记录，r收回。"<<std::endl;jog_reported=true;
      }
      struct pollfd input{STDIN_FILENO,POLLIN,0};
      int available=poll(&input,1,0);
      if(available>0&&(input.revents&(POLLIN|POLLHUP|POLLERR))){
       std::string key;
       if(!std::getline(std::cin,key)){interrupted=1;return;}
       if(key=="q"){interrupted=1;return;}
       if(key=="r"){hold_done=true;std::cout<<"按记录路径正常收回。"<<std::endl;return;}
       if(key=="p"){auto m=sample();std::cout<<"[ANGLE] 肩前抬命令="<<(start[shoulder_slot]-commanded[shoulder_slot])*degrees<<"度；实测="<<(start[shoulder_slot]-m.q[shoulder_slot])*degrees<<"度；肩跟随误差="<<(m.q[shoulder_slot]-commanded[shoulder_slot])*degrees<<"度"<<std::endl;std::cout<<"[JOG] 右肩="<<m.q[shoulder_slot]<<" rad；右肘="<<m.q[elbow_slot]<<" rad；肩侧向="<<m.q[roll_slot]<<" rad；肩旋转="<<m.q[yaw_slot]<<" rad"<<std::endl;return;}
       if(fraction<1){std::cout<<"上一小步尚未结束，请等待STEP_DONE。"<<std::endl;return;}
       if(key=="h"){
        auto measured=sample();bool settled=true;for(size_t i=0;i<commanded.size();++i)settled=settled&&std::abs(measured.q[i]-commanded[i])<=.10;
        if(!settled){std::cout<<"关节实测尚未到位，未保存。"<<std::endl;return;}
        auto recorded=return_path;if(wall_130_motion::difference(recorded.back(),commanded)>1e-6)recorded.push_back(commanded);
        nlohmann::json data={{"schema_version",1},{"sdk_joint_indices",joints},{"command_path_rad",recorded},{"measured_end_rad",measured.q},{"contact_verified",false},{"visual_mapping_calibrated",false}};
        try{arm_preset::parse(data);}catch(const std::exception& e){std::cout<<"轨迹未保存："<<e.what()<<std::endl;return;}
        std::cout<<"[TRAJECTORY] "<<data.dump()<<std::endl;
        std::cout<<"轨迹已交给记录器保存；请确认终端出现[PRESET_SAVED]文件路径。"<<std::endl;return;
       }
       auto plan=plan_jog(key,commanded[shoulder_slot]-start[shoulder_slot],commanded[elbow_slot]-start[elbow_slot],commanded[roll_slot]-start[roll_slot],start[elbow_slot],commanded[yaw_slot]-start[yaw_slot]);
       if(!plan.move){std::cout<<"指令无效或达到本次空载调整范围；未移动。"<<std::endl;return;}
       auto candidate=commanded;
       candidate[shoulder_slot]=start[shoulder_slot]+plan.shoulder;candidate[elbow_slot]=start[elbow_slot]+plan.elbow;
       candidate[roll_slot]=start[roll_slot]+plan.roll;candidate[yaw_slot]=start[yaw_slot]+plan.yaw;
       bool bounded=true;for(size_t i=0;i<candidate.size();++i)bounded=bounded&&std::isfinite(candidate[i])&&candidate[i]>=lower[i]&&candidate[i]<=upper[i];
       if(!bounded||!fault(sample(),commanded,Clock::now(),true).empty()){std::cout<<"当前状态不允许该小步；未移动。"<<std::endl;return;}
       auto measured_now=sample();bool followed=true;
       for(size_t i=0;i<commanded.size();++i)followed=followed&&std::abs(measured_now.q[i]-commanded[i])<=.10;
       if(!followed){std::cerr<<"[FOLLOW_BLOCK] 当前关节跟随偏差超过5.73度，拒绝继续调整；可p查看或r收回。"<<std::endl;return;}
       return_path.push_back(commanded);
       jog_goal=candidate;jog_to=wall_130_motion::segment(commanded,jog_goal);jog_duration=wall_raise::duration(commanded,jog_to);
       jog_from=commanded;jog_began=trajectory_time;target=jog_to;jog_reported=false;
       std::cout<<"[JOG] "<<key<<"：右肩目标偏移="<<plan.shoulder*degrees<<" 度；右肘目标偏移="<<plan.elbow*degrees<<" 度；肩侧向目标偏移="<<plan.roll*degrees<<" 度；肩旋转目标偏移="<<plan.yaw*degrees<<" 度"<<std::endl;
      }
     })){
      auto held_pose=sample();
      double shoulder_change=held_pose.q[shoulder_slot]-start[shoulder_slot];
      double elbow_change=held_pose.q[elbow_slot]-start[elbow_slot];
      movement_verified=std::abs(held_pose.q[shoulder_slot]-commanded[shoulder_slot])<=.06&&std::abs(held_pose.q[elbow_slot]-commanded[elbow_slot])<=.06;
      std::cout<<"[RESULT] 停留末右肩变化="<<shoulder_change*degrees<<" 度；右肘变化="<<elbow_change*degrees
               <<" 度；"<<(movement_verified?"肩肘均有实测运动":"肩肘未同时通过运动确认")<<std::endl;
      if(!movement_verified)healthy=false;
     }
    }
    } // high_ready
    manual_hold=false;
    // Reverse the actual commanded path; do not use elbow-first shortcut from a high pose.
    bool guard_ok=!guard_failed&&fault(sample(),commanded,Clock::now(),true).empty();
    if(guard_ok){
     for(auto it=return_path.rbegin();it!=return_path.rend();++it){
      double difference=0;for(size_t i=0;i<commanded.size();++i)difference=std::max(difference,std::abs(commanded[i]-(*it)[i]));
      if(difference<.0001)continue;
      if(!move("[RETURN-PATH] 沿记录路径收回",*it,std::max(1.,difference/.06))){guard_ok=false;break;}
     }
     if(guard_ok)std::cout<<"已完成空载准备并沿路径收回；未触墙。"<<std::endl;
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
