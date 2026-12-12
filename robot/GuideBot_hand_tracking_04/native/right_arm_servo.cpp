// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include "jog_logic.hpp"
#include "acquire_settle.hpp"
#include "press_trial.hpp"
#include "servo_ipc.hpp"
#include "servo_step_policy.hpp"
#include "working_pose_plan.hpp"
#include <memory>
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
#include <unistd.h>
using Clock=std::chrono::steady_clock;
using LowState=unitree_hg::msg::dds_::LowState_;
using LowCmd=unitree_hg::msg::dds_::LowCmd_;
constexpr std::array<int,10> joints{{15,16,17,18,19,22,23,24,25,26}};
constexpr int shoulder_slot=5;
constexpr double delta=-.55; // Shoulder: -31.51 degrees, observation stage 02.
constexpr int elbow_slot=8;
constexpr int roll_slot=6; // Right shoulder roll, SDK index23; manual side steps only.
constexpr double elbow_delta=.40; // Elbow: +22.92 degrees.
const std::array<double,10> lower{{-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-3.0892,-2.2515,-2.618,-1.0472,-1.97222}};
const std::array<double,10> upper{{2.6704,2.2515,2.618,2.0944,1.97222,2.6704,1.5882,2.618,2.0944,1.97222}};
struct Sample{std::array<double,10> q{},tau{};std::array<double,12> leg_q{};double leg=0,gyro=0,arm_speed=0,tilt=0;int leg_index=-1;unsigned mode_pr=0;bool finite=true,received=false;unsigned keys=0;Clock::time_point time{};};
struct PassiveStats{unsigned count=0,leg_hits=0,gyro_hits=0,tilt_hits=0;double leg_max=0,gyro_max=0,tilt_max=0;};
PassiveStats stats;
std::mutex mutex; Sample latest; volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void receive(const void* raw){
 auto& msg=*static_cast<const LowState*>(raw);Sample s;s.mode_pr=msg.mode_pr();s.received=true;s.time=Clock::now();
 for(size_t i=0;i<joints.size();++i){auto& m=msg.motor_state()[joints[i]];s.q[i]=m.q();s.tau[i]=m.tau_est();s.finite=s.finite&&std::isfinite(m.q())&&std::isfinite(m.dq());s.arm_speed=std::max(s.arm_speed,std::abs(double(m.dq())));}
 for(int i=0;i<12;++i){s.leg_q[i]=msg.motor_state()[i].q();double v=msg.motor_state()[i].dq();s.finite=s.finite&&std::isfinite(v);if(std::abs(v)>s.leg){s.leg=std::abs(v);s.leg_index=i;}}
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
 press_trial::Pose hover{},touch{};touch[8]=.005;
 require(press_trial::valid(hover,touch));touch[8]=.03;require(!press_trial::valid(hover,touch));touch[8]=0;touch[6]=.005;require(!press_trial::valid(hover,touch));
 touch=hover;touch[8]=.005;press_trial::Pulse pulse;pulse.begin(hover,touch,0);
 require(press_trial::close(pulse.sample(0),hover));require(press_trial::close(pulse.sample(2.1),touch));require(press_trial::close(pulse.sample(4.3),hover));require(!pulse.active());
 require(plan_jog("u",-.55,.40).move);require(plan_jog("b",-.55,.40).move);
 require(!plan_jog("u",-.70,.4).move);require(!plan_jog("d",0,.4).move);
 require(!plan_jog("b",-.55,.5).move);require(!plan_jog("s",-.55,0).move);
 require(!plan_jog("press",-.55,.4).move);
 require(plan_jog("i",-.55,.4,0).move);require(plan_jog("o",-.55,.4,0).move);
 require(!plan_jog("i",-.55,.4,.08).move);require(!plan_jog("o",-.55,.4,-.04).move);
 require(joints[roll_slot]==23);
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
 const bool servo_mode=argc==2&&(std::string(argv[1])=="--servo-session"||std::string(argv[1])=="--servo-calibration");
 const bool calibration_mode=servo_mode&&std::string(argv[1])=="--servo-calibration";
 const bool pose_only_mode=argc==2&&std::string(argv[1])=="--working-pose-test";
 if(argc!=1&&!servo_mode&&!pose_only_mode){std::cerr<<"Use --servo-session or --servo-calibration\n";return 2;}
 std::unique_ptr<working_pose_plan::Plan> work_plan;
 if(servo_mode||pose_only_mode){
  const char* path=std::getenv("GUIDEBOT_WORK_POSE_PLAN");
  if(!path||!*path){std::cerr<<"缺少已核定的工作姿态路径，未启动运动。\n";return 2;}
  try{work_plan.reset(new working_pose_plan::Plan(working_pose_plan::load(path)));}
  catch(const std::exception& e){std::cerr<<e.what()<<"；未启动运动。\n";return 2;}
 }
 if(work_plan)std::cout<<"工作高度姿态测试：按已核定路径分段慢抬；正常结束沿路径反向收回。\n"
 <<"此入口不执行按钮按压；工作姿态尚需现场验证可达性和相机可见性。\n";
 else std::cout<<"右臂组合测试：抬到已测试的第二档姿态后，最多保持60秒，接受人工微调，再依次返回。\n"
 <<"默认空载微调；仅在现场记录并确认短轨迹后才能单次试按。u/d调肩，b/s调肘，i/o调侧向；r收回，q停止。\n";
 std::cout<<"接管期间左臂保持启动姿态。四个未核实腕轴、腰和腿不发送位置控制。\n"
 <<"请保持原地站立，不操作行走摇杆；Ctrl+C取消。\n输入 RUN 并回车才开始："<<std::flush;
 if(!isatty(STDIN_FILENO)){std::cerr<<"必须在现场交互终端运行，未启动。\n";return 2;}
 std::string answer;if(!std::getline(std::cin,answer)||answer!="RUN")return 0;
 std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);
 try{
  ControllerLock controller_lock;
  std::unique_ptr<ServoIPC> servo;if(servo_mode)servo.reset(new ServoIPC());
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  auto deadline=Clock::now()+std::chrono::seconds(6);auto quiet=Clock::time_point{};
  while(Clock::now()<deadline&&!interrupted){auto s=sample();if(fault(s,s.q,Clock::now()).empty()&&s.arm_speed<.12){if(quiet==Clock::time_point{})quiet=Clock::now();if(Clock::now()-quiet>=std::chrono::milliseconds(600))break;}else quiet={};std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  Sample initial=sample();if(quiet==Clock::time_point{}||Clock::now()-quiet<std::chrono::milliseconds(600)||!fault(initial,initial.q,Clock::now()).empty())throw std::runtime_error("robot did not remain stationary; no control started");
  if(work_plan&&initial.mode_pr!=0)throw std::runtime_error("model-based raise needs PR joint state; no control started");
  if(work_plan){working_pose_plan::Pose measured{};for(size_t i=0;i<5;++i)measured[i]=initial.q[5+i];
   if(!working_pose_plan::start_matches(*work_plan,measured,initial.leg_q))throw std::runtime_error("starting arm/stance differs from reviewed raise plan; no control started");}
  auto start=initial.q,raised=start,target=start;raised[shoulder_slot]+=delta;target=raised;target[elbow_slot]+=elbow_delta;
  if(work_plan){target=start;for(size_t i=0;i<5;++i)target[5+i]=work_plan->goal[i];raised=target;}
  for(size_t i=0;i<joints.size();++i)if(target[i]>upper[i]||target[i]<lower[i])throw std::runtime_error("combination target outside model limits; no control started");
  unitree::robot::ChannelPublisher<LowCmd> pub("rt/arm_sdk");pub.InitChannel();LowCmd cmd{};
  for(auto& m:cmd.motor_cmd()){m.q(0);m.dq(0);m.kp(0);m.kd(0);m.tau(0);}
  std::array<double,10> commanded=start;double weight=0;bool healthy=true;bool guard_failed=false;
  double peak_delta=0;bool movement_verified=false;bool manual_hold=false,hold_done=false,acquiring=false,press_active=false;std::array<double,10> press_tau{};
  const double degrees=180./3.141592653589793;
  std::cout<<"[MEASURE] 初始右肩="<<start[shoulder_slot]<<" rad；目标="<<target[shoulder_slot]
           <<" rad；计划变化="<<(target[shoulder_slot]-start[shoulder_slot])*degrees<<" 度"<<std::endl;
  std::cout<<"[MEASURE] 初始右肘="<<start[elbow_slot]<<" rad；目标="<<target[elbow_slot]
           <<" rad；计划变化="<<(target[elbow_slot]-start[elbow_slot])*degrees<<" 度"<<std::endl;
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began,previous=began;
   double active_elapsed=0;bool waiting=false;acquire_guard::Settling settling;
   while(true){auto now=Clock::now();double dt=std::chrono::duration<double>(now-previous).count();previous=now;
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now,acquiring);
    auto decision=acquiring?settling.update(std::chrono::duration<double>(now.time_since_epoch()).count(),measured.leg,measured.gyro):acquire_guard::Decision::Continue;
    if(decision==acquire_guard::Decision::Abort&&reason.empty())reason="acquisition did not settle within bounded wait";
    if(now-wake>std::chrono::milliseconds(50))reason="control loop delayed";
    if(work_plan&&measured.mode_pr!=0)reason="joint state mode changed during model path";
    if(press_active)for(int slot:{shoulder_slot,elbow_slot})
     if(!std::isfinite(measured.tau[slot])||std::abs(measured.tau[slot]-press_tau[slot])>1.0)reason="estimated joint torque changed during press";
    if(!reason.empty()){std::cerr<<"STOP: "<<reason<<"; leg="<<measured.leg<<" (continue_limit=0.18, abort_limit="<<(acquiring?.25:.18)<<"), leg_index="<<measured.leg_index
     <<"; gyro="<<measured.gyro<<" (limit=0.15); tilt="<<measured.tilt<<" (limit=0.35)"
     <<"; lowstate_age_ms="<<std::chrono::duration<double,std::milli>(now-measured.time).count()<<std::endl;healthy=false;guard_failed=true;return false;}
    if(decision==acquire_guard::Decision::Hold){
     if(!waiting)std::cout<<"[ACQUIRE-HOLD] 踝/腿部短暂调整，暂停增加接管权重；leg="<<measured.leg<<"，等待低于0.18并持续稳定0.2秒。"<<std::endl;
     waiting=true;publish(pub,cmd,commanded,weight);
     wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);continue;
    }
    if(waiting){std::cout<<"[ACQUIRE-RESUME] 已稳定，继续接管。"<<std::endl;waiting=false;dt=0;}
    active_elapsed+=dt;double t=std::min(1.,active_elapsed/duration);
    next(t);publish(pub,cmd,commanded,weight);if(t>=1||(manual_hold&&hold_done)){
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
   bool shoulder_ready=false, elbow_ready=false;press_trial::Pose hover{},contact{};press_trial::Pulse press_pulse;
   acquiring=true;bool acquired=phase("[1/7] 渐进接管，保持原姿态",2.,[&](double t){weight=t;});acquiring=false;
   auto raise_work_pose=[&](){
    if(!work_plan)return move("[2/7] 右肩缓慢前抬约31.5度",raised,6.);
    size_t number=0;
    for(const auto& stage:work_plan->stages){
     auto goal=start;for(size_t i=0;i<5;++i)goal[5+i]=stage.right[i];
     std::cout<<"[RAISE-STAGE] "<<++number<<"/"<<work_plan->stages.size()<<std::endl;
     acquiring=true;bool ok=move("按已核定路径分段抬手",goal,stage.duration);
     if(ok&&stage.settle>0)ok=phase("阶段停稳",stage.settle,[&](double){commanded=goal;});acquiring=false;
     if(!ok)return false;
    }
    return true;
   };
   if(acquired&&raise_work_pose()){
    double measured_shoulder=sample().q[shoulder_slot]-start[shoulder_slot];
    shoulder_ready=work_plan?true:motion_confirmed(measured_shoulder,delta);
    if(work_plan){auto measured=sample();for(size_t i=0;i<5;++i)if(std::abs(measured.q[5+i]-target[5+i])>.06)shoulder_ready=false;}
    if(!shoulder_ready){std::cout<<"工作姿态未达到实测确认门槛，不继续。"<<std::endl;healthy=false;}
    if(shoulder_ready&&(work_plan||move("[3/7] 保持右肩，右肘缓慢弯曲约23度",target,5.))){
     elbow_ready=true;
     manual_hold=true;hold_done=false;
     // Discard characters typed while the arm was still raising. Commands start after the READY prompt.
     tcflush(STDIN_FILENO,TCIFLUSH);
     bool have_hover=false,have_contact=false,press_armed=false,return_after_press=false;
     auto mark=[&](const char* kind){auto measured=sample();
      std::cout<<"[POSE] {\"kind\":\""<<kind<<"\",\"sdk_joint_indices\":[15,16,17,18,19,22,23,24,25,26],\"command_q_rad\":[";
      for(size_t i=0;i<commanded.size();++i){if(i)std::cout<<",";std::cout<<commanded[i];}
      std::cout<<"],\"measured_q_rad\":[";for(size_t i=0;i<commanded.size();++i){if(i)std::cout<<",";std::cout<<measured.q[i];}
      std::cout<<"],\"height_measured_m\":null,\"contact_verified\":false}"<<std::endl;
     };
     bool servo_engaged=false,servo_contact=false,servo_hover_saved=false,servo_need_hover=false;
     press_trial::Pose servo_hover{};long long last_frame=-1;
     const std::string nonce=std::to_string(getpid())+"-"+std::to_string(std::chrono::duration<double>(Clock::now().time_since_epoch()).count());
     auto client_seen=Clock::now(),contact_began=Clock::now();
     auto jog_from=commanded,jog_to=commanded;auto jog_began=Clock::now()-std::chrono::seconds(2);bool jog_reported=true;
     std::cout<<"微调命令：u 肩再前抬一点，d 肩退回一点，b 肘再弯一点，s 肘伸回一点。\n"
              <<"每次1.7度，用1秒；i 侧向正一步，o 侧向反一步（每步约1.1度）；r 收回，q 停止释放，p 打印关节。每次输入后回车。"<<std::endl;
     std::cout<<"READY：现在才开始接收指令。n/m肩精调、f/v肘精调，每次0.29度。\n"
              <<"h记录预备，t记录轻按末点（只记录、不前进），g返回预备。\n"
              <<"试按前先g；输入ARM_PRESS确认已现场检查短轨迹，再输入a单次试按。未记录/未确认会拒绝。"<<std::endl;
     if(servo_mode)std::cout<<"[SERVO_READY] 自动视觉接口已就绪，等待协调器；非标定模式禁止标定步长。"<<std::endl;
     if(phase("[4/7] CAMERA_HOLD 保持与微调",servo_mode?120.:60.,[&](double){
      auto now=Clock::now();double fraction=std::min(1.,std::chrono::duration<double>(now-jog_began).count());
      if(press_pulse.active()){
       commanded=press_pulse.sample(std::chrono::duration<double>(now.time_since_epoch()).count());press_active=press_pulse.active();
       if(!press_active){std::cout<<"[PRESS_DONE] 已退回预备点，请检查亮灯；此消息不代表按压成功。"<<std::endl;
        jog_from=commanded;jog_to=commanded;jog_began=now-std::chrono::seconds(2);fraction=1;
        if(return_after_press)hold_done=true;}
      }else for(size_t i=0;i<joints.size();++i)commanded[i]=jog_from[i]+(jog_to[i]-jog_from[i])*fraction;
      if(fraction>=1&&!jog_reported){auto m=sample();
       std::cout<<"[JOG-MEASURE] 右肩="<<m.q[shoulder_slot]<<" rad；右肘="<<m.q[elbow_slot]<<" rad；肩侧向="<<m.q[roll_slot]
                <<" rad；侧向相对初始="<<(m.q[roll_slot]-start[roll_slot])*degrees<<" 度"<<std::endl;jog_reported=true;}
      if(servo_mode){
       servo->poll([&](const ServoIPC::Json& request)->ServoIPC::Json{
        const auto method=request.at("method").get<std::string>();
        if(method!="hello"&&request.value("session",std::string())!=nonce)throw std::runtime_error("servo session mismatch");
        client_seen=Clock::now();servo_engaged=true;
        if(method=="hello"||method=="state"){
         auto m=sample();return {{"ok",true},{"session",nonce},{"idle",fraction>=1.},{"q_command",{commanded[shoulder_slot],commanded[roll_slot],commanded[elbow_slot]}},
          {"q_measured",{m.q[shoulder_slot],m.q[roll_slot],m.q[elbow_slot]}},{"contact_mode",servo_contact}};
        }
        if(method=="hold"){
         jog_from=commanded;jog_to=commanded;jog_began=Clock::now()-std::chrono::seconds(2);return {{"ok",true}};
        }
        if(method=="mark_hover"){
         if(fraction<1)throw std::runtime_error("arm still moving");servo_hover=commanded;servo_hover_saved=true;return {{"ok",true}};
        }
        if(method=="contact_guard"){
         if(!servo_hover_saved)throw std::runtime_error("no confirmed hover");servo_contact=true;press_active=true;press_tau=sample().tau;contact_began=Clock::now();return {{"ok",true}};
        }
        if(method=="retract"){
         jog_from=commanded;jog_to=commanded;jog_began=Clock::now()-std::chrono::seconds(2);
         servo_need_hover=servo_hover_saved;hold_done=true;return {{"ok",true}};
        }
        if(method=="abort"){interrupted=1;return {{"ok",true}};}
        if(method!="step")throw std::runtime_error("unsupported servo method");
        if(fraction<1)throw std::runtime_error("arm still moving");
        const double stamp=request.at("observed_monotonic").get<double>();
        const double age=std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-stamp;
        const auto frame=request.at("frame").get<long long>();
        auto dq=request.at("dq").get<std::vector<double>>();
        auto candidate=work_plan?servo_step_policy::local_candidate(commanded,target,dq,age,frame,last_frame,calibration_mode,servo_contact,servo_hover,
           std::chrono::duration<double>(Clock::now()-contact_began).count()):
           servo_step_policy::candidate(commanded,start,dq,age,frame,last_frame,calibration_mode,servo_contact,servo_hover,
           std::chrono::duration<double>(Clock::now()-contact_began).count());
        const auto reason=fault(sample(),candidate,Clock::now());if(!reason.empty())throw std::runtime_error(reason);
        jog_from=commanded;jog_to=candidate;jog_began=Clock::now();last_frame=frame;jog_reported=false;
        return {{"ok",true},{"accepted_frame",frame}};
       });
       if(servo_contact&&Clock::now()-contact_began>std::chrono::seconds(8)){
        std::cerr<<"接触观察达到时间上限，退回预备并收手。"<<std::endl;
        jog_from=commanded;jog_to=commanded;jog_began=Clock::now()-std::chrono::seconds(2);servo_need_hover=servo_hover_saved;hold_done=true;
       }
       if(servo_engaged&&Clock::now()-client_seen>std::chrono::seconds(2)){
        std::cerr<<"视觉协调器心跳超时，停止并释放。"<<std::endl;interrupted=1;
       }
       return;
      }
      struct pollfd input{STDIN_FILENO,POLLIN,0};
      int available=poll(&input,1,0);
      if(available>0&&(input.revents&(POLLIN|POLLHUP|POLLERR))){
       std::string key;
       if(!std::getline(std::cin,key)){interrupted=1;return;}
       if(pose_only_mode&&key!="q"&&key!="r"&&key!="h"&&key!="p"){
        std::cout<<"工作姿态观察模式仅支持h记录、p查询、r收回、q取消。"<<std::endl;return;
       }
       if(key=="q"){interrupted=1;return;}
       if(key=="r"&&press_pulse.active()){press_pulse.retreat(commanded,hover,std::chrono::duration<double>(Clock::now().time_since_epoch()).count());return_after_press=true;return;}
       if(key=="r"){hold_done=true;std::cout<<"开始收回。"<<std::endl;return;}
       if(key=="p"){auto m=sample();std::cout<<"[JOG] 右肩="<<m.q[shoulder_slot]<<" rad；右肘="<<m.q[elbow_slot]<<" rad；肩侧向="<<m.q[roll_slot]<<" rad"<<std::endl;return;}
       if(press_pulse.active()){std::cout<<"试按进行中，等待退回；q可取消。"<<std::endl;return;}
       if(fraction<1){std::cout<<"上一小步尚未结束，请稍后再输入。"<<std::endl;return;}
       if(key=="h"){hover=commanded;have_hover=true;have_contact=false;press_armed=false;mark("hover");std::cout<<"已记录预备姿态。"<<std::endl;return;}
       if(key=="t"){
        press_armed=false;have_contact=false;
        if(!have_hover||!press_trial::valid(hover,commanded)){std::cout<<"轻按轨迹无效：先h，再仅用肩/肘精调；最大变化每轴0.86度，其他轴保持。"<<std::endl;return;}
        contact=commanded;have_contact=true;press_armed=false;mark("contact");std::cout<<"已记录末点，不会额外前进。"<<std::endl;return;
       }
       if(key=="g"){
        press_armed=false;
        if(!have_hover||(!press_trial::close(hover,commanded)&&!press_trial::valid(hover,commanded))){std::cout<<"当前不在已记录预备附近，拒绝自动返回预备。"<<std::endl;return;}
        jog_from=commanded;jog_to=hover;jog_began=Clock::now();jog_reported=false;std::cout<<"缓慢退回已记录预备。"<<std::endl;return;
       }
       if(key=="ARM_PRESS"){
        press_armed=press_trial::can_arm(have_hover,have_contact,hover,contact,commanded,sample().q);
        std::cout<<(press_armed?"已确认本次短轨迹；输入a只执行一次。":"尚未具备短轨迹或不在预备位置，未启用试按。")<<std::endl;return;
       }
       if(key=="a"){
        if(!press_trial::can_execute(press_armed,have_hover,have_contact,hover,contact,commanded,sample().q)){std::cout<<"试按未启用；需要h/t有效记录、g退回并输入ARM_PRESS。"<<std::endl;return;}
        press_armed=false;press_tau=sample().tau;press_pulse.begin(hover,contact,std::chrono::duration<double>(Clock::now().time_since_epoch()).count());press_active=true;
        std::cout<<"[PRESS_START] 单次短轨迹试按，2秒接近、0.2秒保持、2秒退回。"<<std::endl;return;
       }
       press_armed=false;
       auto plan=plan_jog(key,commanded[shoulder_slot]-start[shoulder_slot],commanded[elbow_slot]-start[elbow_slot],commanded[roll_slot]-start[roll_slot]);
       if(!plan.move){std::cout<<"指令无效或达到本次空载调整范围；未移动。"<<std::endl;return;}
       auto candidate=commanded;
       candidate[shoulder_slot]=start[shoulder_slot]+plan.shoulder;candidate[elbow_slot]=start[elbow_slot]+plan.elbow;
       candidate[roll_slot]=start[roll_slot]+plan.roll;
       if(!fault(sample(),candidate,Clock::now()).empty()){std::cout<<"当前状态不允许该小步；未移动。"<<std::endl;return;}
       jog_from=commanded;jog_to=candidate;jog_began=Clock::now();target=jog_to;jog_reported=false;
       std::cout<<"[JOG] "<<key<<"：右肩目标偏移="<<plan.shoulder*degrees<<" 度；右肘目标偏移="<<plan.elbow*degrees<<" 度；肩侧向目标偏移="<<plan.roll*degrees<<" 度"<<std::endl;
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
     manual_hold=false;
     if(servo_mode&&servo_need_hover&&!guard_failed&&fault(sample(),commanded,Clock::now()).empty())
       move("[SERVO-RETREAT] 回到已确认预备位置",servo_hover,2.);
    }
    manual_hold=false;
    if(press_pulse.active()&&!guard_failed&&fault(sample(),commanded,Clock::now()).empty()){
     auto from_press=commanded;
     phase("[PRESS-RETREAT] 观察窗口结束，先退回预备",2.,[&](double t){for(size_t i=0;i<commanded.size();++i)commanded[i]=from_press[i]+(hover[i]-from_press[i])*t;});
    }
    press_active=false;
    // A measured-response failure permits bounded return; a state/stop guard failure does not.
    bool guard_ok=!guard_failed&&fault(sample(),commanded,Clock::now()).empty();
    if(guard_ok&&work_plan){
     acquiring=true;guard_ok=move("回到工作姿态中心",target,2.);
     for(int index=static_cast<int>(work_plan->stages.size())-2;guard_ok&&index>=0;--index){
      auto goal=start;for(size_t i=0;i<5;++i)goal[5+i]=work_plan->stages[index].right[i];
      guard_ok=move("沿已核定分段路径收手",goal,work_plan->stages[index+1].duration);
     }
     if(guard_ok)guard_ok=move("返回启动姿态",start,work_plan->stages.front().duration);acquiring=false;
     if(!guard_ok)healthy=false;
     else{std::cout<<"已沿工作姿态路径收回；仍需确认原生释放完成。"<<std::endl;}
    }
    if(guard_ok&&!work_plan){
     if(std::abs(commanded[roll_slot]-start[roll_slot])>.001){
      auto side_home=commanded;side_home[roll_slot]=start[roll_slot];
      guard_ok=move("[RETURN-SIDE] 肩侧向先返回",side_home,3.);
     }
     auto retract=commanded;retract[elbow_slot]=start[elbow_slot];
     if(guard_ok&&(elbow_ready||std::abs(commanded[elbow_slot]-start[elbow_slot])>.001))
      guard_ok=move("[5/7] 保持右肩，右肘返回",retract,5.);
     if(guard_ok&&move("[6/7] 右肩返回启动姿态",start,6.)){
      auto returned=sample();double shoulder_error=returned.q[shoulder_slot]-start[shoulder_slot];
      double elbow_error=returned.q[elbow_slot]-start[elbow_slot];double roll_error=returned.q[roll_slot]-start[roll_slot];
      std::cout<<"[RESULT] 返回误差：右肩="<<shoulder_error*degrees<<" 度；右肘="<<elbow_error*degrees<<" 度；肩侧向="<<roll_error*degrees<<" 度"<<std::endl;
      if(healthy&&movement_verified&&std::abs(shoulder_error)<=.04&&std::abs(elbow_error)<=.04&&std::abs(roll_error)<=.04)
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
