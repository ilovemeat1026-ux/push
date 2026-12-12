#include "base_policy.hpp"
#include "live_approach.hpp"
#include "verified_approach.hpp"
#include "controller_lock.hpp"
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <nlohmann/json.hpp>
#include <array>
#include <cstdlib>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>
#include <sys/prctl.h>
using Clock=std::chrono::steady_clock;using J=nlohmann::json;
std::mutex mx;volatile sig_atomic_t stopped=0;
struct State {double x=0,y=0,yaw=0,waist=0,waist_speed=0,tilt=0,gyro=0,yaw_rate=0,velocity=0;bool down=false,pr_mode=false,finite=false;unsigned keys=0;Clock::time_point low{},odom{};} state;
double seconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
void stop(int){stopped=1;}
State snapshot(){std::lock_guard<std::mutex>l(mx);return state;}
void low(const void*raw){auto&m=*static_cast<const unitree_hg::msg::dds_::LowState_*>(raw);std::lock_guard<std::mutex>l(mx);state.low=Clock::now();state.tilt=std::max(std::abs(m.imu_state().rpy()[0]),std::abs(m.imu_state().rpy()[1]));state.gyro=0;for(auto v:m.imu_state().gyroscope())state.gyro=std::max(state.gyro,std::abs(double(v)));state.yaw_rate=std::abs(double(m.imu_state().gyroscope()[2]));state.waist=m.motor_state()[12].q();state.waist_speed=m.motor_state()[12].dq();auto&r=m.motor_state();state.pr_mode=m.mode_pr()==0;state.down=state.pr_mode&&r[22].q()>.10&&r[22].q()<.40&&r[23].q()>-.45&&r[23].q()<-.15&&r[25].q()>.60&&r[25].q()<.95&&std::abs(r[24].q())<.20&&std::abs(r[26].q())<.15&&r[15].q()>.10&&r[15].q()<.40&&r[18].q()>.60&&r[18].q()<.95;state.keys=unsigned(m.wireless_remote()[2])|(unsigned(m.wireless_remote()[3])<<8);state.finite=true;for(int i:{15,16,17,18,19,22,23,24,25,26})state.finite=state.finite&&std::isfinite(r[i].q())&&std::isfinite(r[i].dq());state.finite=state.finite&&std::isfinite(state.tilt)&&std::isfinite(state.gyro)&&std::isfinite(state.waist)&&std::isfinite(state.waist_speed);}
void odom(const void*raw){auto&m=*static_cast<const unitree_go::msg::dds_::SportModeState_*>(raw);std::lock_guard<std::mutex>l(mx);state.x=m.position()[0];state.y=m.position()[1];state.yaw=m.imu_state().rpy()[2];state.velocity=std::hypot(m.velocity()[0],m.velocity()[1]);state.odom=Clock::now();}
bool valid(const State&s,bool moving=false){auto now=Clock::now();return s.finite&&s.pr_mode&&(moving||s.down)&&s.keys==0&&s.tilt<.10&&(moving||s.gyro<.35)&&std::isfinite(s.x)&&std::isfinite(s.y)&&std::isfinite(s.yaw)&&std::isfinite(s.velocity)&&(moving||s.velocity<base_policy::max_feedback_speed)&&now-s.low<std::chrono::milliseconds(150)&&now-s.odom<std::chrono::milliseconds(200)&&(moving||base_policy::waist_still(s.waist_speed));}
bool vision(const char*path){try{std::ifstream in(path);J j;in>>j;double age=seconds()-j.at("time").get<double>();if(age<0||age>=.35)return false;if(j.at("valid").get<bool>())return true;double target_age=seconds()-j.at("target_time").get<double>(),forward=j.at("target_forward_m"),lateral=j.at("target_lateral_m");return verified_approach::dropout_reason(j.value("reason",std::string()))&&j.value("camera_healthy",false)&&target_age>=0&&target_age<.25&&std::isfinite(forward)&&forward>=.32&&forward<=2.&&std::isfinite(lateral)&&std::abs(lateral)<=.65;}catch(...){return false;}}
int main(int argc,char**argv){
 bool continuous=false,odometry_goal=false;double live_forward=1e9,live_lateral=0;verified_approach::Goal verified_goal;
 bool probe=argc==2&&std::string(argv[1])=="--probe";
 if(argc==2&&std::string(argv[1])=="--check"){base_policy::validate(.02,0,0);std::cout<<"[BASE_CHECK] policy valid; no DDS initialized, motor_commands_sent=0\n";return 0;}
 if(!probe&&argc!=4){std::cerr<<"--probe or request.json vision-watch.json operator-permit.json\n";return 2;}
 double dx=0,dy=0,turn=0,requested_speed=base_policy::translation_speed,requested_turn_speed=base_policy::turn_command_speed,command_expiry=.12,path_limit=0;
 try{if(!probe){std::ifstream in(argv[1]);J j;in>>j;dx=j.at("dx_m");dy=j.at("dy_m");turn=j.at("yaw_rad");requested_turn_speed=j.value("turn_speed_rad_s",base_policy::turn_command_speed);command_expiry=j.value("command_duration_s",.12);base_policy::validate_turn_test(requested_turn_speed,command_expiry);if(std::abs(turn)<.0001&&(std::abs(command_expiry-.12)>1e-6||std::abs(requested_turn_speed-base_policy::turn_command_speed)>1e-6))throw std::runtime_error("turn diagnostic options only apply to pure rotation");requested_speed=j.value("speed_m_s",base_policy::translation_speed);base_policy::validate_speed(requested_speed);continuous=j.value("continuous_approach",false);odometry_goal=j.value("odometry_goal",false);if(odometry_goal&&!j.value("verified_stance",false))throw std::runtime_error("odometry goal requires verified stance");if(continuous){verified_goal={j.at("target_goal_forward_m"),j.at("target_goal_lateral_m"),j.at("initial_target_forward_m"),j.at("initial_target_lateral_m"),dx,dy};verified_goal.validate(turn,j.value("verified_stance",false));}else base_policy::validate(dx,dy,turn);path_limit=j.value("path_limit_m",std::hypot(dx,dy)+.12);if(!std::isfinite(path_limit)||path_limit<=0||path_limit>2.0)throw std::runtime_error("invalid remaining path budget");std::ifstream pin(argv[3]);J permit;pin>>permit;double age=seconds()-permit.at("confirmed_at").get<double>();if(!permit.at("operator_run").get<bool>()||age<0||age>300)throw std::runtime_error("operator RUN permit missing/expired");}
 ControllerLock arm;ControllerLock navigation("/tmp/g1_local_stance_velocity.lock");
 std::string velocity_lock=std::string(getenv("HOME"))+"/.local/state/guidebot/navigation/velocity.lock";ControllerLock legacy_velocity(velocity_lock.c_str());
 unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
 unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> ls("rt/lowstate");ls.InitChannel(low,1);
 unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_> os("rt/odommodestate");os.InitChannel(odom,1);
 unitree::robot::g1::LocoClient client;client.SetTimeout(.08f);client.Init();std::this_thread::sleep_for(std::chrono::milliseconds(800));int fsm=-1;int code=client.GetFsmId(fsm);int fsm_mode=-1,balance_mode=-1;int fm_code=client.GetFsmMode(fsm_mode),bm_code=client.GetBalanceMode(balance_mode);std::cout<<"[BASE_MODE] "<<J({{"fsm",fsm},{"fsm_return",code},{"fsm_mode",fsm_mode},{"fsm_mode_return",fm_code},{"balance_mode",balance_mode},{"balance_mode_return",bm_code}}).dump()<<std::endl;auto origin=snapshot();
 if(probe){std::cout<<J({{"fsm",fsm},{"fsm_return",code},{"state_valid",valid(origin)},{"arms_down",origin.down},{"odom_age_s",std::chrono::duration<double>(Clock::now()-origin.odom).count()},{"low_age_s",std::chrono::duration<double>(Clock::now()-origin.low).count()},{"waist_rad",origin.waist},{"motor_commands_sent",0}}).dump()<<std::endl;std::cout.flush();std::_Exit(code==0&&base_policy::allowed_fsm(fsm)&&valid(origin)?0:2);}
 J issues=J::array();bool retryable=true;auto issue=[&](bool fail,const char*name,bool transient){if(fail){issues.push_back(name);if(!transient)retryable=false;}};
 auto pre_now=Clock::now();
 issue(code!=0,"fsm_query_failed",false);issue(!base_policy::allowed_fsm(fsm),"walking_mode_required",false);
 issue(!origin.finite||!std::isfinite(origin.x)||!std::isfinite(origin.y)||!std::isfinite(origin.yaw)||!std::isfinite(origin.velocity),"nonfinite_state",false);
 issue(!origin.down,"arms_not_down_or_wrong_motor_mode",false);issue(origin.keys!=0,"remote_button_active",false);
 issue(origin.tilt>=.10,"body_tilt_limit",false);issue(origin.gyro>=.35,"body_angular_speed_limit",false);
 issue(origin.velocity>=base_policy::max_feedback_speed,"base_speed_limit",false);
 issue(pre_now-origin.low>=std::chrono::milliseconds(150),"lowstate_stale",true);
 issue(pre_now-origin.odom>=std::chrono::milliseconds(200),"odometry_stale",true);
 issue(!base_policy::waist_still(origin.waist_speed),"waist_not_stationary",true);
 issue(origin.velocity>=.025,"base_not_stationary",true);issue(origin.gyro>=.10,"body_not_stationary",true);
 issue(!vision(argv[2]),"vision_not_ready",true);
 if(!issues.empty()){
  J vision_state;try{std::ifstream in(argv[2]);in>>vision_state;}catch(...){vision_state=nullptr;}
  std::cout<<"[BASE_REJECT] "<<J({{"schema_version",1},{"phase","precheck"},{"motor_commands_sent",0},{"retryable",retryable},{"reasons",issues},{"vision",vision_state},{"fsm",fsm},{"speed_m_s",origin.velocity},{"gyro_rad_s",origin.gyro},{"waist_speed_rad_s",origin.waist_speed}}).dump()<<std::endl;
  std::cout.flush();std::_Exit(2);
 }
 std::signal(SIGINT,stop);std::signal(SIGTERM,stop);std::signal(SIGHUP,stop);prctl(PR_SET_PDEATHSIG,SIGTERM);pid_t parent=getppid();
 // Short robot-side command expiry bounds motion even if coordinator/native process dies.
 double angle=origin.yaw+origin.waist;double gx=origin.x+std::cos(angle)*dx-std::sin(angle)*dy,gy=origin.y+std::sin(angle)*dx+std::cos(angle)*dy,goal_yaw=origin.yaw+turn;
 double begin=seconds(),last=begin,last_mode=begin,last_report=begin;
 double vx=0,vy=0,wz=0,path_distance=0;State previous=origin;
 base_policy::BodyGyroGuard body_gyro;
 base_policy::BodySpeedGuard body_speed;
 base_policy::ArmsDownGuard arms_down_guard;
 bool reached=false,braking=false,settled=false,progress=false;double still_since=0;
 std::string failure;std::ofstream trace(std::string(argv[1])+".telemetry.jsonl");
 auto diagnostics=[&](const State&s){auto now=Clock::now();return J({{"elapsed_s",seconds()-begin},{"low_age_s",std::chrono::duration<double>(now-s.low).count()},{"odom_age_s",std::chrono::duration<double>(now-s.odom).count()},{"arms_down",s.down},{"pr_mode",s.pr_mode},{"keys",s.keys},{"tilt_rad",s.tilt},{"gyro_rad_s",s.gyro},{"yaw_rate_rad_s",s.yaw_rate},{"waist_rad",s.waist},{"waist_speed_rad_s",s.waist_speed},{"speed_m_s",s.velocity},{"x",s.x},{"y",s.y},{"yaw",s.yaw},{"command",{vx,vy,wz}},{"braking",braking},{"path_distance_m",path_distance}});};
 std::cout<<"[BASE_BEGIN] "<<J({{"odometry_goal",odometry_goal},{"continuous_approach",continuous},{"target_goal_forward_m",verified_goal.x},{"target_goal_lateral_m",verified_goal.y},{"dx_m",dx},{"dy_m",dy},{"yaw_rad",turn},{"command_duration_s",command_expiry},{"translation_speed_m_s",requested_speed},{"waist_step_change_limit_rad",base_policy::waist_step_change_limit},{"waist_center_required",false},{"gyro_soft_rad_s",.35},{"gyro_soft_hold_s",.080},{"gyro_hard_rad_s",.50},{"turn_command_rad_s",requested_turn_speed},{"arms_down_hold_s",.120},{"speed_soft_m_s",.40},{"speed_soft_hold_s",.080},{"speed_hard_m_s",.60}}).dump()<<std::endl;
 try{while(!stopped&&getppid()==parent){double now=seconds(),dt=now-last;last=now;auto s=snapshot();
  path_distance+=std::hypot(s.x-previous.x,s.y-previous.y);previous=s;
  auto info=diagnostics(s);trace<<info.dump()<<"\n";trace.flush();
  if(now-last_report>.25){std::cout<<"[BASE_FEEDBACK] "<<info.dump()<<std::endl;last_report=now;}
  if(now-begin>(continuous?12.:5.))throw std::runtime_error(continuous?"continuous approach timeout (12s)":"base step timeout (5s)");
  if(dt>.15)throw std::runtime_error("control loop stalled (>150ms)");
  if(body_speed.stop(now,s.velocity))throw std::runtime_error("base speed guard (0.40m/s for80ms or0.60m/s immediate): "+info.dump());
  if(body_gyro.stop(now,s.gyro))throw std::runtime_error("body angular speed guard (0.35rad/s for80ms or0.50rad/s immediate): "+info.dump());
  if(arms_down_guard.stop(now,s.down))throw std::runtime_error("arms-down gait envelope absent for120ms: "+info.dump());
  if(!valid(s,true))throw std::runtime_error("robot moving-state guard: "+info.dump());
  if(!base_policy::waist_step_ok(origin.waist,s.waist))throw std::runtime_error("waist changed over 0.12rad during base step: "+info.dump());
  if(continuous&&!odometry_goal){
   try{std::ifstream vin(argv[2]);J live;vin>>live;live_forward=live.at("target_forward_m").get<double>();live_lateral=live.at("target_lateral_m").get<double>();
    double mx=std::cos(origin.yaw)*(s.x-origin.x)+std::sin(origin.yaw)*(s.y-origin.y),my=-std::sin(origin.yaw)*(s.x-origin.x)+std::cos(origin.yaw)*(s.y-origin.y);
    if(!verified_goal.live_valid(seconds(),live.at("time").get<double>(),live.at("target_time").get<double>(),live.value("camera_healthy",false),live_forward,live_lateral,mx,my,base_policy::wrap(s.yaw-origin.yaw)))throw std::runtime_error("live target or camera invalid/stale/outside corridor");
   }catch(const std::exception&e){throw std::runtime_error(std::string("visual watchdog: ")+e.what());}
  }else if(!odometry_goal&&!vision(argv[2])){std::ifstream vin(argv[2]);std::string detail((std::istreambuf_iterator<char>(vin)),{});throw std::runtime_error("visual watchdog: "+detail);}
  if(now-last_mode>.4){int current=-1;if(client.GetFsmId(current)||current!=fsm)throw std::runtime_error("locomotion mode changed");last_mode=now;}
  double moved=std::hypot(s.x-origin.x,s.y-origin.y);if(moved>std::hypot(dx,dy)+.04||path_distance>(continuous?path_limit:std::min(path_limit,std::hypot(dx,dy)+.12))||std::abs(base_policy::wrap(s.yaw-origin.yaw))>.075)throw std::runtime_error("measured step displacement limit");
  double ex=gx-s.x,ey=gy-s.y,ew=base_policy::wrap(goal_yaw-s.yaw);
  bool turning=std::abs(turn)>.0001;
  double distance=std::hypot(dx,dy),remaining=turning?0:((gx-s.x)*(gx-origin.x)+(gy-s.y)*(gy-origin.y))/distance;
  if(!braking&&(turning?base_policy::brake_turn(ew,turn,s.yaw_rate):(continuous&&!odometry_goal)?(base_policy::brake_translation(std::min(remaining,verified_goal.remaining(live_forward,live_lateral,base_policy::wrap(s.yaw-origin.yaw))),distance-remaining,s.velocity)):base_policy::brake_translation(remaining,distance-remaining,s.velocity))){
   braking=true;std::cout<<"[BASE_BRAKE] "<<J({{"remaining_m",remaining},{"live_target_forward_m",live_forward},{"continuous_approach",continuous},{"remaining_yaw_rad",ew},{"turn_brake_margin_rad",base_policy::turn_brake_margin(s.yaw_rate)},{"forward_progress_m",distance-remaining},{"speed_m_s",s.velocity}}).dump()<<std::endl;
  }
  if(braking){
   vx=vy=wz=0;
   if(valid(s)&&s.velocity<.025&&s.gyro<.10){if(still_since==0)still_since=now;}else still_since=0;
   if(still_since>0&&now-still_since>=.6){
    settled=true;reached=(continuous&&odometry_goal)?std::hypot(ex,ey)<.03:continuous?(verified_goal.arrived(live_forward,live_lateral)&&std::hypot(ex,ey)<.035):base_policy::arrived(ex,ey,ew,turning);
    // Partial progress is accepted only after stopping; coordinator always remeasures/replans.
    double lateral=turning?0:std::abs((s.x-origin.x)*(gy-origin.y)-(s.y-origin.y)*(gx-origin.x))/distance;
    progress=turning?base_policy::turn_progress(turn,base_policy::wrap(s.yaw-origin.yaw),moved):moved>=.005&&lateral<.025&&std::hypot(ex,ey)<distance-.005;
    if(!reached&&!progress)failure="stopped without useful progress; inspect telemetry";
    break;
   }
  }else{
   double tx=0,ty=0,tw=0;
   if(turning)tw=base_policy::turn_command(ew,requested_turn_speed);
   else {double left=std::hypot(ex,ey);double ux=ex/std::max(.001,left),uy=ey/std::max(.001,left);double speed=continuous?std::min(requested_speed,std::max(.06,.9*left)):requested_speed;tx=speed*(std::cos(s.yaw)*ux+std::sin(s.yaw)*uy);ty=speed*(-std::sin(s.yaw)*ux+std::cos(s.yaw)*uy);}
   vx+=base_policy::limit(tx-vx,.6*dt);vy+=base_policy::limit(ty-vy,.6*dt);wz+=base_policy::limit(tw-wz,.4*dt);
  }
  if(client.SetVelocity(vx,vy,wz,command_expiry))throw std::runtime_error("SetVelocity rejected");
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
 }}catch(const std::exception&e){failure=e.what();}
 vx=vy=wz=0;
 // Even on a guard failure, keep issuing zero and observe the actual stop.
 // Failure remains a failure: settling never authorizes arm handoff after an abort.
 double stop_begin=seconds(),stop_still=0;int stop_return=0;bool stop_verified=false;
 const bool visual_abort=failure.rfind("visual watchdog:",0)==0;
 double stop_path_begin=path_distance,stop_yaw_begin=previous.yaw,last_wait_report=stop_begin;
 while(true){
  int rc=client.SetVelocity(0,0,0,.12);if(rc)stop_return=rc;
  std::this_thread::sleep_for(std::chrono::milliseconds(40));auto s=snapshot();
  path_distance+=std::hypot(s.x-previous.x,s.y-previous.y);previous=s;
  auto info=diagnostics(s);info["phase"]="stop_verify";trace<<info.dump()<<"\n";trace.flush();
  if(valid(s)&&s.velocity<.025&&s.gyro<.10){if(stop_still==0)stop_still=seconds();}else stop_still=0;
  if(stop_still>0&&seconds()-stop_still>=.6){stop_verified=true;break;}
  if(seconds()-stop_begin>=2.5){
   bool healthy=valid(s)&&s.velocity<base_policy::max_feedback_speed&&s.gyro<.35&&base_policy::waist_step_ok(origin.waist,s.waist);
   if(!base_policy::extend_visual_stop(visual_abort,bool(stopped)||getppid()!=parent,healthy,stop_return,path_distance-stop_path_begin,path_distance,path_limit,base_policy::wrap(s.yaw-stop_yaw_begin)))break;
   if(seconds()-last_wait_report>=1){std::cout<<"[WAIT_STOP] zero velocity only; waiting for verified stop, speed="<<s.velocity<<std::endl;last_wait_report=seconds();}
  }
 }
 settled=stop_verified&&stop_return==0;
 if(settled&&failure.empty()&&std::abs(turn)>.0001){auto s=previous;double actual=base_policy::wrap(s.yaw-origin.yaw);reached=base_policy::arrived(0,0,base_policy::wrap(goal_yaw-s.yaw),true);progress=base_policy::turn_progress(turn,actual,std::hypot(s.x-origin.x,s.y-origin.y));if(!reached&&!progress)failure="stopped without useful progress; inspect telemetry";}
 if(!settled&&failure.empty())failure="stop/waist-stability verification failed; arm handoff blocked";
 auto end=previous;std::cout<<"[BASE_END] "<<J({{"reached",reached},{"settled",settled},{"stop_return",stop_return},{"progress",progress},{"path_distance_m",path_distance},{"elapsed_s",seconds()-begin},{"final_state",diagnostics(end)},{"actual_distance_m",std::hypot(end.x-origin.x,end.y-origin.y)},{"actual_yaw_rad",base_policy::wrap(end.yaw-origin.yaw)},{"reason",failure},{"cancelled",bool(stopped)}}).dump()<<std::endl;
 // Dedicated one-shot process: all zero-command/stop verification and logs are
 // complete. Avoid the deployed CycloneDDS subscriber destructor callback race.
 // Kernel process cleanup releases DDS sockets and controller lock descriptors.
 trace.close();std::cout.flush();std::cerr.flush();
 std::_Exit((reached||progress)&&settled&&failure.empty()&&!stopped?0:2);
 }catch(const std::exception&e){std::cerr<<"[BASE_REJECT] "<<e.what()<<std::endl;return 2;}
}
