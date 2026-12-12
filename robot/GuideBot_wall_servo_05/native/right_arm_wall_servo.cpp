// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include "wall_4dof_logic.hpp"
#include "hold_policy.hpp"
#include "arm_preset_plan.hpp"
#include "preset_replay_timing.hpp"
#include "wall_130_raise_plan.hpp"
#include "wall_130_motion.hpp"
#include <vector>
#include "visual_calibration_logic.hpp"
#include "operator_confirmation.hpp"
#include "calibration_telemetry.hpp"
#include "control_priority.hpp"
#include "visual_step_packet.hpp"
#include "calibration_session.hpp"
#include "preposition05.hpp"
#include "servo_recovery_policy.hpp"
#include "smooth_acquire.hpp"
#include "balance_transient_guard.hpp"
#include <cstdlib>
#include <cstdint>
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
struct Sample{std::array<double,10> q{},tau{};std::array<double,12> leg_q{};double leg=0,gyro=0,arm_speed=0,tilt=0;int leg_index=-1;bool finite=true,received=false;unsigned keys=0;int mode_pr=0;Clock::time_point time{};};
struct PassiveStats{unsigned count=0,leg_hits=0,gyro_hits=0,tilt_hits=0;double leg_max=0,gyro_max=0,tilt_max=0;unsigned leg_hits_025=0;double burst_started=-1,longest_burst=0;};
PassiveStats stats;
std::mutex mutex; Sample latest; volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void receive(const void* raw){
 auto& msg=*static_cast<const LowState*>(raw);Sample s;s.mode_pr=msg.mode_pr();s.received=true;s.time=Clock::now();
 for(size_t i=0;i<joints.size();++i){auto& m=msg.motor_state()[joints[i]];s.q[i]=m.q();s.tau[i]=m.tau_est();s.finite=s.finite&&std::isfinite(m.q())&&std::isfinite(m.dq());s.arm_speed=std::max(s.arm_speed,std::abs(double(m.dq())));}
 for(int i=0;i<12;++i){s.leg_q[i]=msg.motor_state()[i].q();s.finite=s.finite&&std::isfinite(s.leg_q[i]);double v=msg.motor_state()[i].dq();s.finite=s.finite&&std::isfinite(v);if(std::abs(v)>s.leg){s.leg=std::abs(v);s.leg_index=i;}}
 for(auto v:msg.imu_state().gyroscope()){s.finite=s.finite&&std::isfinite(v);s.gyro=std::max(s.gyro,std::abs(double(v)));}
 for(int i=0;i<2;++i){double v=msg.imu_state().rpy()[i];s.finite=s.finite&&std::isfinite(v);s.tilt=std::max(s.tilt,std::abs(v));}
 uint16_t keys=0;std::memcpy(&keys,&msg.wireless_remote()[2],2);s.keys=keys;
 std::lock_guard<std::mutex> lock(mutex);latest=s;
 ++stats.count;stats.leg_hits+=(s.leg>=.18);stats.gyro_hits+=(s.gyro>=.15);stats.tilt_hits+=(s.tilt>=.35);
 const double seconds=std::chrono::duration<double>(s.time.time_since_epoch()).count();
 if(s.leg>=.25){++stats.leg_hits_025;if(stats.burst_started<0)stats.burst_started=seconds;stats.longest_burst=std::max(stats.longest_burst,seconds-stats.burst_started);}
 else if(stats.burst_started>=0){stats.longest_burst=std::max(stats.longest_burst,seconds-stats.burst_started);stats.burst_started=-1;}
 stats.leg_max=std::max(stats.leg_max,s.leg);stats.gyro_max=std::max(stats.gyro_max,s.gyro);stats.tilt_max=std::max(stats.tilt_max,s.tilt);
}
Sample sample(){std::lock_guard<std::mutex> lock(mutex);return latest;}
std::string fault(const Sample& s,const std::array<double,10>& target,Clock::time_point now,bool acquisition=false){
 if(interrupted)return "operator interrupted";
 if(!s.received||now-s.time>std::chrono::milliseconds(200))return "lowstate absent or stale";
 if(!s.finite)return "nonfinite state";
 if(s.mode_pr!=0)return "unsupported motor mode; PR required";
 if((s.keys&1)&&(s.keys&16))return "remote R1+R2 stop";
 if(s.leg>=(acquisition?.40:.18))return "leg joint speed reached limit";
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
 s.leg=.25;require(fault(s,q,s.time,true).empty());s.leg=.40;require(!fault(s,q,s.time,true).empty());s.leg=.191244;s.gyro=.15;require(!fault(s,q,s.time,true).empty());s.gyro=0;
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
 if(argc==2&&std::string(argv[1])=="--version"){std::cout<<"wall-servo-05-integrated-r3"<<std::endl;return 0;}
 if(argc==2&&(std::string(argv[1])=="--check"||std::string(argv[1])=="--self-test"))return self_test();
 if(argc==2&&(std::string(argv[1])=="--check-scheduler"||std::string(argv[1])=="--timing-probe")){
  try{
   calibration_scheduling::ControlPriority priority;
   std::cout<<"[SCHEDULER_OK] 仅当前线程SCHED_RR优先级10；未初始化DDS，不发送机器人命令。"<<std::endl;
   if(std::string(argv[1])=="--timing-probe"){
    auto previous=Clock::now(),until=previous+std::chrono::seconds(5);double worst=0;int cycles=0;bool pass=true;
    while(Clock::now()<until){auto now=Clock::now();double gap=std::chrono::duration<double>(now-previous).count();previous=now;
     worst=std::max(worst,gap*1000.);pass&=visual_calibration::control_gap_healthy(gap);++cycles;
     std::this_thread::sleep_until(now+std::chrono::milliseconds(2));
    }
    std::cout<<"[TIMING_PROBE] cycles="<<cycles<<" max_gap_ms="<<worst<<" limit_ms=50 result="<<(pass?"PASS":"FAIL")<<" motor_commands_sent=0"<<std::endl;
    return pass?0:1;
   }
   return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
 }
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
 int vision_fd=-1;
 if(const char* value=std::getenv("GUIDEBOT_CAL_VISION_FD"))vision_fd=std::atoi(value);
 if(vision_fd<3){std::cerr<<"请使用start_approach.sh，缺少视觉监测管道，未接管。"<<std::endl;return 2;}
 if(fcntl(vision_fd,F_SETFL,O_NONBLOCK)<0)return 2;
 visual_calibration::VisionGate vision;
 auto refresh_vision=[&](){
  char bytes[128];ssize_t n=0;
  while((n=read(vision_fd,bytes,sizeof(bytes)))>0){
   if(n%16!=0){vision.update(0,false);return false;}
   for(ssize_t i=0;i<n;i+=16){double sent;std::uint64_t valid;
    std::memcpy(&sent,bytes+i,8);std::memcpy(&valid,bytes+i+8,8);
    vision.update(sent,std::isfinite(sent)&&valid==1);}
  }
  return vision.ready(std::chrono::duration<double>(Clock::now().time_since_epoch()).count());
 };
 int telemetry_fd=-1;
 if(const char* value=std::getenv("GUIDEBOT_CAL_TELEMETRY_FD"))telemetry_fd=std::atoi(value);
 if(telemetry_fd<3){std::cerr<<"缺少独立采样管道，请使用start_approach.sh，未启动。"<<std::endl;return 2;}
 int step_fd=-1;
 if(const char* value=std::getenv("GUIDEBOT_SERVO_STEP_FD"))step_fd=std::atoi(value);
 if(step_fd<3||fcntl(step_fd,F_SETFL,O_NONBLOCK)<0){std::cerr<<"缺少闭环指令管道，未启动。"<<std::endl;return 2;}
 const bool continuous_hold=true;
 if(argc!=2){std::cerr<<"Use preset JSON path or --check"<<std::endl;return 2;}
 arm_preset::Plan saved;try{saved=arm_preset::load(argv[1]);}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
 std::cout<<"墙面视觉闭环05（05视觉与同次抬手标定）：回放预备动作；GO只需一次，视觉丢失保持姿态、恢复后继续。r收回，q/Ctrl+C取消。\n"
 <<"抬手后相机/方块有效而指端未找到时，允许额外最多10度小步抬高；仅接近墙前4厘米，不触碰。确认活动空间无障碍。输入 RUN 并回车："<<std::flush;
 if(!isatty(STDIN_FILENO)){std::cerr<<"必须在现场交互终端运行，未启动。\n";return 2;}
 const auto confirmation=operator_confirmation::wait_for_run(std::cin,std::cout);
 if(confirmation==operator_confirmation::Result::Cancel)return 0;
 if(confirmation!=operator_confirmation::Result::Run)return 2;
 std::cout<<"[RUN_CONFIRMED] 已收到现场RUN，开始状态检查。"<<std::endl;
 std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);std::signal(SIGHUP,signal_stop);std::signal(SIGPIPE,SIG_IGN);
 const pid_t owner_pid=getppid();
 if(owner_pid<=1||prctl(PR_SET_PDEATHSIG,SIGTERM)!=0||getppid()!=owner_pid){std::cerr<<"控制终端进程已结束或无法设置退出处理，未接管。"<<std::endl;return 2;}
 try{
  ControllerLock controller_lock;
  visual_calibration::Telemetry telemetry(telemetry_fd);
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  auto deadline=Clock::now()+std::chrono::seconds(6);auto quiet=Clock::time_point{};
  while(Clock::now()<deadline&&!interrupted){auto s=sample();if(fault(s,s.q,Clock::now()).empty()&&s.arm_speed<.12){if(quiet==Clock::time_point{})quiet=Clock::now();if(Clock::now()-quiet>=std::chrono::milliseconds(600))break;}else quiet={};std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  Sample initial=sample();if(quiet==Clock::time_point{}||Clock::now()-quiet<std::chrono::milliseconds(600)||!fault(initial,initial.q,Clock::now()).empty())throw std::runtime_error("robot did not remain stationary; no control started");
  auto start=initial.q;
  if(!arm_preset::start_matches(saved,start))throw std::runtime_error("起始上肢姿态与记录不一致，未接管");
  auto route=arm_preset::expand(saved);
  unitree::robot::ChannelPublisher<LowCmd> pub("rt/arm_sdk");pub.InitChannel();LowCmd cmd{};
  for(auto& m:cmd.motor_cmd()){m.q(0);m.dq(0);m.kp(0);m.kd(0);m.tau(0);}
  calibration_scheduling::ControlPriority control_priority;
  std::cout<<"[SCHEDULER_OK] 控制线程SCHED_RR优先级10；原50ms控制间隔保护保留。"<<std::endl;
  std::vector<std::array<double,10>> return_path{start};
  std::array<double,10> commanded=start;double weight=0;bool healthy=true;bool guard_failed=false;
  double peak_delta=0;bool movement_verified=false;bool manual_hold=false,hold_done=false,acquiring=false;
  const double degrees=180./3.141592653589793;
  const bool need_calibration=std::getenv("GUIDEBOT_NEED_CALIBRATION")!=nullptr;
  bool calibrated_here=false;
  bool vision_trial_active=false,vision_waiting=false,soft_pause_requested=false,visual_step_cancelled=false,manual_retract_requested=false;double resume_packet_after=0;
  servo_recovery::Gate vision_wait;
  std::string telemetry_label;double telemetry_time=-1;
  double max_loop_gap_ms=0;
  double trajectory_time=0; // Advance only while the bounded body-settle gate allows motion.
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began,previous=began;
   double active_elapsed=0;bool waiting=false;balanced_guard::Settling settling;
   while(true){refresh_vision();auto now=Clock::now();double dt=std::chrono::duration<double>(now-previous).count();previous=now;wake=now;max_loop_gap_ms=std::max(max_loop_gap_ms,dt*1000.);
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now,true);
    auto decision=settling.update(std::chrono::duration<double>(now.time_since_epoch()).count(),measured.leg,measured.gyro,measured.leg_q);
    if(decision==acquire_guard::Decision::Abort&&reason.empty())reason=settling.reason();
    if(!visual_calibration::control_gap_healthy(dt))reason="actual control cycle gap exceeded 50ms";
    if(!reason.empty()){double leg_position_change=0;for(size_t i=0;i<12;++i)leg_position_change=std::max(leg_position_change,std::abs(measured.leg_q[i]-initial.leg_q[i]));std::cerr<<"STOP: "<<reason<<"; leg="<<measured.leg<<" (pause=0.18, sustained_limit=0.25/50ms, immediate_limit=0.40), leg_index="<<measured.leg_index
     <<"; gyro="<<measured.gyro<<" (limit=0.15); tilt="<<measured.tilt<<" (limit=0.35)"
     <<"; acquire_weight="<<weight<<"; leg_position_change_rad="<<leg_position_change<<"; loop_gap_ms="<<dt*1000.<<"; lowstate_age_ms="<<std::chrono::duration<double,std::milli>(now-measured.time).count()<<std::endl;healthy=false;guard_failed=true;return false;}
    const double wall_seconds=std::chrono::duration<double>(now.time_since_epoch()).count();
    if(!telemetry_label.empty()&&wall_seconds-telemetry_time>=.1){telemetry_time=wall_seconds;
     telemetry.submit(vision_waiting?(calibrated_here||!need_calibration?"servo_waiting_visual":"cal_waiting_visual"):telemetry_label,measured.q,commanded,wall_seconds);}
    if(vision_trial_active){
     auto view=vision_wait.update(wall_seconds,vision.ready(wall_seconds));
     if(view==visual_calibration::VisionDecision::Hold){
      if(!vision_waiting){std::cout<<"[VISION_HOLD] 有效视觉暂时中断，保持当前姿态；恢复后自动重测并继续。r收回，q取消。"<<std::endl;visual_step_cancelled=true;}
      vision_waiting=true;
      // Operator cancellation remains responsive even during an indefinite visual wait.
      struct pollfd input{STDIN_FILENO,POLLIN,0};
      if(manual_hold&&poll(&input,1,0)>0){std::string key;
       if(!std::getline(std::cin,key)||key=="q"){interrupted=1;continue;}
       if(key=="r"){manual_retract_requested=true;vision_trial_active=false;vision_waiting=false;}
      }
      if(!manual_retract_requested){publish(pub,cmd,commanded,weight);wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);continue;}
     }
     if(vision_waiting){std::cout<<"[VISION_RESUME] 有效观测已恢复，重新测量当前指尖后继续闭环。"<<std::endl;vision_waiting=false;resume_packet_after=wall_seconds;dt=0;}
    }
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
   acquiring=true;bool ok=phase("[ACQUIRE] 4秒平滑接管，站立波动时冻结权重",smooth_acquire::duration,[&](double t){weight=smooth_acquire::weight(t);});acquiring=false;
   for(const auto& point:route){
    if(!ok)break;
    double d=wall_130_motion::difference(commanded,point);if(d<1e-6)continue;
    ok=move("[REPLAY-FAST] 沿原路径加速回放",point,preset_replay_timing::duration(d));
    if(!ok)break;return_path.push_back(commanded);
    ok=phase("[SETTLE] 检查关节跟随",.3,[&](double){});
    if(ok){auto m=sample();for(size_t i=0;i<10;++i)if(std::abs(m.q[i]-commanded[i])>.10){ok=false;healthy=false;std::cerr<<"跟随不足，停止回放，准备收回。"<<std::endl;break;}}
   }
   if(ok&&need_calibration){
    manual_hold=true;hold_done=false;telemetry_label="cal_ready";
    auto baseline=commanded;const auto original_preposition=commanded;visual_calibration::Schedule schedule;
    auto raise_from=commanded,raise_to=commanded;bool raising=false;double raise_started=0,raise_duration=1;
    bool requested=false,failed=false;double stable_since=-1,trial_start=0;std::string last_label;
    std::uint64_t cal_request=0;
    std::cout<<"[CAL_READY] 当前参考缺少匹配映射；u小步抬高/d退回，每次约1.7度、最多再抬10度；等RAISE_DONE后输入GO，先标定再接近。r收回，q取消。"<<std::endl;
    ok=phase("[HOLD] 等待GO与真实视觉",120.,[&](double){
     const double now=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
     if(manual_retract_requested){hold_done=true;return;}
     visual_step_cancelled=false;
     struct pollfd input{STDIN_FILENO,POLLIN,0};
     if(poll(&input,1,0)>0){std::string key;
      if(!std::getline(std::cin,key)||key=="q"){interrupted=1;return;}
      if(key=="r"){manual_retract_requested=true;vision_trial_active=false;hold_done=true;return;}
      if((key=="u"||key=="d")&&!schedule.started&&!failed&&!raising){
       auto candidate=commanded;
       if(preposition05::target(commanded[5],original_preposition[5],key=="u",candidate[5])&&candidate[5]>=arm_preset::lo[5]&&candidate[5]<=arm_preset::hi[5]){
        raise_from=commanded;raise_to=candidate;telemetry_label="cal_raising";raise_started=trajectory_time;raise_duration=std::max(1.,std::abs(candidate[5]-commanded[5])/.015);raising=true;requested=false;stable_since=-1;
        std::cout<<"[RAISE_STEP] 原预备姿势基础上继续抬高 "<<(original_preposition[5]-candidate[5])*degrees<<" 度；等RAISE_DONE后继续。"<<std::endl;
       }else std::cout<<"[RAISE_REJECT] 达到本次小步抬高范围。"<<std::endl;
      }
      if(key=="GO"&&raising){std::cout<<"[WAIT_RAISE] 小步抬高手臂尚未完成，请等RAISE_DONE后输入GO。"<<std::endl;}
      if(key=="GO"&&!raising&&!schedule.started&&!failed){requested=true;stable_since=-1;std::cout<<"[WAIT_VISION] 已收到GO；等待真实观测，随后标定及接近。"<<std::endl;}
     }
     if(raising){
      const double t=std::min(1.,(trajectory_time-raise_started)/raise_duration);
      for(int i=0;i<10;++i)commanded[i]=raise_from[i]+(raise_to[i]-raise_from[i])*t;
      if(t>=1){raising=false;baseline=commanded;telemetry_label="cal_ready";return_path.push_back(commanded);std::cout<<"[RAISE_DONE] 本步完成，保持中；确认活动空间后可继续u/d，指端入镜后GO。"<<std::endl;}
      return;
     }
     if(requested&&!schedule.started){
      if(vision.ready(now)){
       if(stable_since<0)stable_since=now;
       if(now-stable_since>=.2){baseline=commanded;schedule.started=true;trial_start=trajectory_time;vision_trial_active=true;std::cout<<"[CAL_BEGIN] 同次抬手三轴标定开始。"<<std::endl;}
      }else stable_since=-1;
     }
     if(schedule.started&&!schedule.finished){
      const auto point=schedule.at(trajectory_time-trial_start);
      commanded=baseline;
      if(point.slot>=0)commanded[point.slot]+=point.offset;
      for(int i=0;i<10;++i)if(commanded[i]<arm_preset::lo[i]||commanded[i]>arm_preset::hi[i]){interrupted=1;return;}
      if(point.done){schedule.finished=true;vision_trial_active=false;telemetry_label="cal_complete";std::cout<<"[CAL_COMPLETE] 已返回预备命令，等待实测映射核验。"<<std::endl;}
      else telemetry_label=point.label;
      if(telemetry_label!=last_label){last_label=telemetry_label;std::cout<<"[CAL_PHASE] "<<telemetry_label<<std::endl;}
     }
     visual_step::Packet packet{};ssize_t count;
     while((count=read(step_fd,&packet,sizeof(packet)))>0){
      if(count!=sizeof(packet)){interrupted=1;return;}
      if(packet.kind==6&&!schedule.started&&!failed&&!raising&&visual_step::fresh(packet,now,cal_request)){
       cal_request=packet.request;auto candidate=commanded;
       if(packet.dq[0]==0&&packet.dq[1]==0&&packet.dq[2]==0&&preposition05::target(commanded[5],original_preposition[5],true,candidate[5])&&candidate[5]>=arm_preset::lo[5]&&candidate[5]<=arm_preset::hi[5]){
        raise_from=commanded;raise_to=candidate;telemetry_label="cal_raising";raise_started=trajectory_time;raise_duration=std::max(1.,std::abs(candidate[5]-commanded[5])/.015);raising=true;
        std::cout<<"[SEARCH_RAISE] 额外抬高目标="<<(original_preposition[5]-candidate[5])*degrees<<"度；最大10度。"<<std::endl;
       }
      }
      if(packet.kind==4&&visual_step::fresh(packet,now,cal_request)){
       cal_request=packet.request;failed=true;vision_trial_active=false;telemetry_label="cal_failed";
       std::cout<<"[CAL_REJECTED] 映射未通过核验，保持当前姿态；r收回，q取消。"<<std::endl;
      }
      if(!failed&&calibration_session::accept(packet,now,cal_request,schedule.finished)){
       cal_request=packet.request;calibrated_here=true;hold_done=true;
       std::cout<<"[MAPPING_ACCEPTED] 实测映射已核验，保持当前姿势进入接近阶段。"<<std::endl;return;
      }
     }
    });
    manual_hold=false;vision_trial_active=false;vision_waiting=false;visual_step_cancelled=false;
    vision_wait=servo_recovery::Gate{};
    if(!calibrated_here)manual_retract_requested=true;
   }
   if(ok&&!manual_retract_requested){manual_hold=true;hold_done=false;tcflush(STDIN_FILENO,TCIFLUSH);
    const auto center=commanded;
    auto from=commanded,to=commanded;bool moving=false,armed=false,done=false,start_requested=calibrated_here,paused=false;double requested_at=0,valid_since=-1;
    double moved_at=0,duration=1;std::uint64_t last_request=0;
    std::cout<<"[SERVO_READY] 已到预备姿势。输入GO后按视觉小步对准并停在墙前4厘米；r收回，q取消。"<<std::endl;
    phase("[HOLD] 等待现场GO",120.,[&](double){
     double now=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
     if(manual_retract_requested){hold_done=true;return;}
     if(visual_step_cancelled){visual_step_cancelled=false;moving=false;from=to=commanded;return_path.push_back(commanded);}
     if(soft_pause_requested){soft_pause_requested=false;moving=false;armed=false;paused=true;start_requested=false;
      from=to=commanded;return_path.push_back(commanded);}
     struct pollfd input{STDIN_FILENO,POLLIN,0};
     if(poll(&input,1,0)>0){std::string key;if(!std::getline(std::cin,key)||key=="q"){interrupted=1;return;}
      if(key=="r"){vision_trial_active=false;hold_done=true;return;}
      if(key=="GO"&&!armed){start_requested=true;requested_at=now;valid_since=-1;
       std::cout<<"[WAIT_VISION] 已收到GO，等待有效观测，恢复后自动开始；无需重复输入，r收回。"<<std::endl;}

     }
     if(start_requested&&!armed){
      if(vision.ready(now)){
       if(valid_since<0)valid_since=now;
       if(now-valid_since>=.2){armed=true;paused=false;start_requested=false;vision_trial_active=true;std::cout<<"[SERVO_BEGIN] 观测已就绪，视觉闭环开始，目标墙前4厘米。"<<std::endl;}
      }else valid_since=-1;
     }
     if(moving){
      const double t=std::min(1.,(trajectory_time-moved_at)/duration);
      for(size_t i=0;i<10;++i)commanded[i]=from[i]+(to[i]-from[i])*t;
      if(t>=1){moving=false;return_path.push_back(commanded);}
     }
     visual_step::Packet packet{};ssize_t count=0;
     while((count=read(step_fd,&packet,sizeof(packet)))>0){
      now=std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
      if(count!=sizeof(packet)){interrupted=1;return;}
      if(packet.kind==3&&visual_step::fresh(packet,now,last_request)){
       last_request=packet.request;vision_trial_active=false;hold_done=true;return;
      }
      if(packet.kind==4&&visual_step::fresh(packet,now,last_request)){
       last_request=packet.request;moving=false;armed=false;paused=true;start_requested=false;vision_trial_active=false;vision_waiting=false;
       from=to=commanded;return_path.push_back(commanded);vision_wait=servo_recovery::Gate{};
       std::cout<<"[SERVO_PAUSED] 自动调整已取消，保持当前姿态；r收回，q取消。"<<std::endl;continue;
      }
      if(packet.kind==1&&packet.stamp<resume_packet_after)continue;
      if(!armed||done||moving||!vision.ready(now))continue;
      if(packet.kind==2&&visual_step::fresh(packet,now,last_request)){
       last_request=packet.request;done=true;vision_trial_active=false;std::cout<<"[HOVER_REACHED] 闭环已停在墙前；未接触。r收回。"<<std::endl;continue;
      }
      std::array<double,10> candidate{};std::string failure;
      if(!visual_step::candidate(packet,now,last_request,commanded,center,candidate,failure)){
       std::cerr<<"[SERVO_REJECT] "<<failure<<std::endl;continue;
      }
      auto measured=sample();bool follows=true;for(size_t i=0;i<10;++i)follows&=std::abs(measured.q[i]-commanded[i])<=.10;
      if(!follows){std::cerr<<"[SERVO_STOP] 关节跟随不足，停止并沿路径收回。"<<std::endl;healthy=false;vision_trial_active=false;hold_done=true;return;}
      from=commanded;to=candidate;duration=std::max(1.,wall_130_motion::difference(from,to)/.015);moved_at=trajectory_time;moving=true;last_request=packet.request;
     }
     telemetry_label=done?"servo_done":paused?"servo_paused":!armed?"servo_ready":moving?"servo_moving":"servo_idle";
    });manual_hold=false;telemetry_label="servo_retracting";
   }
   if(!guard_failed&&fault(sample(),commanded,Clock::now(),true).empty()){
    for(auto i=return_path.rbegin();i!=return_path.rend();++i){double d=wall_130_motion::difference(commanded,*i);if(d<1e-6)continue;if(!move("[RETURN] 原路径收回",*i,std::max(1.5,d/.04)))break;}
   }
  }catch(...){publish(pub,cmd,commanded,0);throw;}
  // On guard failure/cancel: do not continue the outward or return trajectory.
  // Fade ownership at the freshest measured pose; native standing resumes ownership.
  std::cout<<"[7/7] 释放上肢控制"<<std::endl;
  auto release=sample();auto held=(release.received&&Clock::now()-release.time<std::chrono::milliseconds(200)&&release.finite)?release.q:commanded;
  double from=weight;for(int i=0;i<100;++i){publish(pub,cmd,held,from*(1.-(i+1)/100.));std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  publish(pub,cmd,held,0);sched_param normal_priority{};pthread_setschedparam(pthread_self(),SCHED_OTHER,&normal_priority);
  PassiveStats summary;{std::lock_guard<std::mutex> lock(mutex);summary=stats;}
  std::cout<<"[BALANCE_DIAGNOSTIC] peak_leg_speed="<<summary.leg_max<<" over_0.25_samples="<<summary.leg_hits_025<<" longest_over_0.25_ms="<<summary.longest_burst*1000.<<std::endl;
  sub.CloseChannel();pub.CloseChannel();std::cout<<"已释放。"<<std::endl;return healthy?0:1;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
