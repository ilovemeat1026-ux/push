// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include "tracking_bias.hpp"
#include "wall_4dof_logic.hpp"
#include "hold_policy.hpp"
#include "arm_preset_plan.hpp"
#include "preset_replay_timing.hpp"
#include "wall_130_raise_plan.hpp"
#include "wall_130_motion.hpp"
#include <vector>
#include <sstream>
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
 TrackingBias::check();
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
 const bool continuous_hold=false;
 if(argc!=3){std::cerr<<"Use plan JSON path and inherited command FD or --check"<<std::endl;return 2;}
 int control_fd=std::stoi(argv[2]);if(control_fd<3||fcntl(control_fd,F_SETFL,O_NONBLOCK)<0)return 2;
 std::vector<int> capture_indices;bool request_return=false;
 arm_preset::Plan saved;int raised_index=-1;try{std::ifstream input(argv[1]);nlohmann::json data;input>>data;
 if(data.at("schema_version")!=5||data.at("sdk_joint_indices").get<std::array<int,10>>()!=arm_preset::order||data.at("contact_motion_enabled").get<bool>())throw std::runtime_error("invalid empty-space model plan");
 saved.points=data.at("command_path_rad").get<std::vector<std::array<double,10>>>();
 raised_index=data.at("raised_index").get<int>();capture_indices=data.at("capture_indices").get<std::vector<int>>();
 if(capture_indices.size()<14||capture_indices.size()>20)throw std::runtime_error("invalid capture pose count");
 for(size_t i=0;i<capture_indices.size();++i)if(capture_indices[i]<=raised_index||capture_indices[i]>=int(saved.points.size())||(i&&capture_indices[i]<=capture_indices[i-1]))throw std::runtime_error("invalid capture index");
 if(raised_index<2||raised_index>=int(saved.points.size())-1)throw std::runtime_error("invalid raised stage");
 if(saved.points.size()<2||saved.points.size()>2048)throw std::runtime_error("invalid model path length");
 for(const auto& pose:saved.points)for(int i=0;i<10;++i)if(!std::isfinite(pose[i])||pose[i]<arm_preset::lo[i]||pose[i]>arm_preset::hi[i])throw std::runtime_error("model plan violates joint limits");}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
 const auto plan_start=saved.points.front();
 const auto raised=saved.points[raised_index];
 if(raised[5]<-.25||raised[5]>.20||raised[8]<-.85||raised[8]>-.50){std::cerr<<"invalid folded raised posture"<<std::endl;return 2;}
 for(size_t k=0;k<saved.points.size();++k){const auto& point=saved.points[k];
  for(int i=0;i<10;++i){
   const bool movable=(i>=5&&i<=8);
   if(!movable&&std::abs(point[i]-plan_start[i])>1e-6){std::cerr<<"unexpected moving axis"<<std::endl;return 2;}
  }
  if(point[5]<-1.35||point[5]>.40||point[6]<-.70||point[6]>.15||point[7]<-.35||point[7]>.23||point[8]<-.85||point[8]>1.00||std::abs(point[7]-plan_start[7])>.500001){std::cerr<<"reach110_50 test joint envelope exceeded"<<std::endl;return 2;}
  if(k&&wall_130_motion::difference(point,saved.points[k-1])>.035001){std::cerr<<"reach110_50 test path discontinuity"<<std::endl;return 2;}
 }
 std::cout<<"相机/机身二维标记标定01：空载举手后依次到多个姿态，网页点击同一块固定胶带的中心后继续下一姿态。\n"
 <<"不使用手部深度，不接触墙面。标记看不见可跳过；网页可收回。每个姿态最多等600秒。Ctrl+C取消。\n"
 <<"确认整条手臂路径空旷、离墙至少80厘米。输入 RUN 并回车："<<std::endl;
 if(!isatty(STDIN_FILENO)){std::cerr<<"必须在现场交互终端运行，未启动。\n";return 2;}
 std::string answer;bool confirmed=false;
 while(std::getline(std::cin,answer)){
  auto first=answer.find_first_not_of(" \t\r");auto last=answer.find_last_not_of(" \t\r");answer=(first==std::string::npos)?"":answer.substr(first,last-first+1);
  if(answer=="RUN"){confirmed=true;break;}
  if(answer=="q"||answer=="Q"){std::cout<<"[START_CANCELLED] 已取消，未接管。"<<std::endl;return 0;}
  std::cout<<"[WAIT_RUN] 请单独输入RUN并回车；q取消。当前未启动。"<<std::endl;
 }
 if(!confirmed){std::cout<<"[START_CANCELLED] 输入结束，未接管。"<<std::endl;return 0;}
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
  auto start=initial.q;
  if(!arm_preset::start_matches(saved,start)||wall_130_motion::difference(saved.points.front(),start)>.02)throw std::runtime_error("起始上肢姿态与记录不一致，未接管");
  unitree::robot::ChannelPublisher<LowCmd> pub("rt/arm_sdk");pub.InitChannel();LowCmd cmd{};
  for(auto& m:cmd.motor_cmd()){m.q(0);m.dq(0);m.kp(0);m.kd(0);m.tau(0);}
  std::vector<std::array<double,10>> return_path{start};
  std::array<double,10> reference=start,commanded=start;TrackingBias compensator;double weight=0;bool healthy=true;bool guard_failed=false;
  double peak_delta=0;bool movement_verified=false;bool manual_hold=false,hold_done=false,acquiring=false;
  const double degrees=180./3.141592653589793;
  int capture_id=0;bool jog_active=false;std::array<double,10> jog_target=start,jog_origin=start;std::vector<std::array<double,10>> jog_path;std::string jog_packet;bool reading_jog=false;
  double control_step_dt=0;
  double trajectory_time=0; // Advance only while the bounded body-settle gate allows motion.
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began,previous=began;
   double active_elapsed=0;bool waiting=false;acquire_guard::Settling settling;
   while(true){auto now=Clock::now();double dt=std::chrono::duration<double>(now-previous).count();previous=now;wake=now;
    char operator_command;while(read(control_fd,&operator_command,1)==1){
     if(reading_jog){
      if(operator_command=='\n'){
       reading_jog=false;std::istringstream input(jog_packet);std::array<double,4> shift{};bool valid=manual_hold&&!jog_active;
       for(auto& v:shift)if(!(input>>v)||!std::isfinite(v)||std::abs(v)>.060001)valid=false;
       auto target=reference;for(int i=5;i<=8;++i)target[i]+=shift[i-5];
       for(int i=5;i<=8;++i)if(std::abs(target[i]-jog_origin[i])>.200001)valid=false;
       if(target[5]<-1.35||target[5]>.40||target[6]<-.70||target[6]>.15||target[7]<-.35||target[7]>.23||target[8]<-.85||target[8]>1.00)valid=false;
       if(valid){jog_target=target;jog_active=true;std::cout<<"[CAL_JOG_BEGIN] "<<capture_id<<std::endl;}
       else std::cout<<"[CAL_JOG_REJECTED] 微调超限或当前不能微调。"<<std::endl;
      }else if(jog_packet.size()<256)jog_packet+=operator_command;
      else{reading_jog=false;jog_packet.clear();}
      continue;
     }
     if(operator_command=='J'){reading_jog=true;jog_packet.clear();continue;}
     if(operator_command=='N'&&manual_hold&&!jog_active)hold_done=true;
     if(operator_command=='R'){request_return=true;hold_done=true;}
     if(operator_command=='Q')interrupted=1;
    }
    if(request_return&&!manual_hold)return false;
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now,true);
    auto decision=settling.update(std::chrono::duration<double>(now.time_since_epoch()).count(),measured.leg,measured.gyro);
    if(decision==acquire_guard::Decision::Abort&&reason.empty())reason="body motion did not settle within bounded wait";
    if(!std::isfinite(dt)||dt>.050)reason="control loop delayed";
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
    control_step_dt=std::min(dt,.01);next(t);commanded=compensator.update(reference,measured.q,dt,weight>=.999&&!acquiring);
    auto adjusted_fault=fault(measured,commanded,now,true);if(!adjusted_fault.empty()){healthy=false;guard_failed=true;std::cerr<<"STOP: "<<adjusted_fault<<std::endl;return false;}
    publish(pub,cmd,commanded,weight);if(hold_policy::done(t,manual_hold,hold_done,continuous_hold)){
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
   auto from=reference;
   return phase(name,duration,[&](double t){for(size_t i=0;i<joints.size();++i)reference[i]=from[i]+(to[i]-from[i])*t;});
  };
  try{
   acquiring=true;bool ok=phase("[ACQUIRE] 渐进接管",4.,[&](double t){weight=t;});acquiring=false;
   for(int k=0;k<int(saved.points.size())&&ok;++k){
    const auto& point=saved.points[k];double d=wall_130_motion::difference(reference,point);
    if(d>1e-6){ok=move("[CAL_MOVE] 前往下一采样姿态",point,std::max(.12,d/.08));if(!ok)break;return_path.push_back(reference);}
    if(capture_id<int(capture_indices.size())&&k==capture_indices[capture_id]){
     ok=phase("[CAL_SETTLE] 停稳后才允许采样",1.5,[&](double){});if(!ok)break;
     char discard[64];while(read(control_fd,discard,sizeof(discard))>0){}
     jog_origin=reference;jog_target=reference;jog_path={reference};jog_active=false;
     auto m=sample();std::cout<<"[CAL_CAPTURE_READY] "<<nlohmann::json({{"pose_id",capture_id},{"total",capture_indices.size()},{"q",m.q},{"reference",reference}}).dump()<<std::endl;
     manual_hold=true;hold_done=false;
     ok=phase("[CAL_WAIT] 网页点固定位置采样，或使用小步微调按钮；最多等待600秒",600.,[&](double){
      if(jog_active){
       const double step=.04*control_step_dt;
       for(int i=5;i<=8;++i)reference[i]+=std::max(-step,std::min(step,jog_target[i]-reference[i]));
       if(wall_130_motion::difference(reference,jog_target)<1e-6){
        jog_active=false;jog_path.push_back(reference);auto q=sample();std::cout<<"[CAL_JOG_DONE] "<<nlohmann::json({{"pose_id",capture_id},{"total",capture_indices.size()},{"q",q.q},{"reference",reference}}).dump()<<std::endl;
       }
      }
     });manual_hold=false;
     bool return_requested=request_return;request_return=false;
     if(!guard_failed&&ok){
      for(auto i=jog_path.rbegin();i!=jog_path.rend();++i){double d=wall_130_motion::difference(reference,*i);if(d>1e-6&&!move("[CAL_UNDO_JOG] 沿微调路径退回",*i,std::max(.2,d/.04))){ok=false;break;}}
     }
     request_return=return_requested;
     std::cout<<"[CAL_CAPTURE_CLOSED] "<<capture_id<<std::endl;
     if(!hold_done){std::cout<<"[CAL_TIMEOUT] 未采样，沿原路收回。"<<std::endl;request_return=true;}
     ++capture_id;if(request_return)break;
    }
   }
   std::cout<<"[CAL_SAMPLING_ENDED] 采样动作结束，沿原路径收回。"<<std::endl;
   request_return=false;
   if(!guard_failed&&fault(sample(),commanded,Clock::now(),true).empty()){
    for(auto i=return_path.rbegin();i!=return_path.rend();++i){double d=wall_130_motion::difference(reference,*i);if(d<1e-6)continue;if(!move("[RETURN] 原路径收回",*i,std::max(.12,d/.08)))break;}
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
