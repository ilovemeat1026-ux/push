#include "base_policy.hpp"
#include "goal_policy.hpp"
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
struct State {std::array<double,3> gyro_axes{};double x=0,y=0,yaw=0,waist=0,waist_speed=0,tilt=0,gyro=0,velocity=0;bool down=false,pr_mode=false,finite=false;unsigned keys=0;Clock::time_point low{},odom{};} state;
double seconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
void stop(int){stopped=1;}
State snapshot(){std::lock_guard<std::mutex>l(mx);return state;}
void low(const void*raw){auto&m=*static_cast<const unitree_hg::msg::dds_::LowState_*>(raw);std::lock_guard<std::mutex>l(mx);state.low=Clock::now();state.tilt=std::max(std::abs(m.imu_state().rpy()[0]),std::abs(m.imu_state().rpy()[1]));state.gyro=0;for(int i=0;i<3;++i)state.gyro_axes[i]=m.imu_state().gyroscope()[i];for(auto v:m.imu_state().gyroscope())state.gyro=std::max(state.gyro,std::abs(double(v)));state.waist=m.motor_state()[12].q();state.waist_speed=m.motor_state()[12].dq();auto&r=m.motor_state();state.pr_mode=m.mode_pr()==0;state.down=state.pr_mode&&r[22].q()>.10&&r[22].q()<.40&&r[23].q()>-.45&&r[23].q()<-.15&&r[25].q()>.60&&r[25].q()<.95&&std::abs(r[24].q())<.20&&std::abs(r[26].q())<.15&&r[15].q()>.10&&r[15].q()<.40&&r[18].q()>.60&&r[18].q()<.95;state.keys=unsigned(m.wireless_remote()[2])|(unsigned(m.wireless_remote()[3])<<8);state.finite=true;for(int i:{15,16,17,18,19,22,23,24,25,26})state.finite=state.finite&&std::isfinite(r[i].q())&&std::isfinite(r[i].dq());state.finite=state.finite&&std::isfinite(state.tilt)&&std::isfinite(state.gyro)&&std::isfinite(state.waist)&&std::isfinite(state.waist_speed);}
void odom(const void*raw){auto&m=*static_cast<const unitree_go::msg::dds_::SportModeState_*>(raw);std::lock_guard<std::mutex>l(mx);state.x=m.position()[0];state.y=m.position()[1];state.yaw=m.imu_state().rpy()[2];state.velocity=std::hypot(m.velocity()[0],m.velocity()[1]);state.odom=Clock::now();}
bool valid(const State&s,bool moving=false){auto now=Clock::now();return s.finite&&s.pr_mode&&(moving||s.down)&&s.keys==0&&s.tilt<.10&&(moving||s.gyro<.35)&&std::isfinite(s.x)&&std::isfinite(s.y)&&std::isfinite(s.yaw)&&std::isfinite(s.velocity)&&(moving||s.velocity<base_policy::max_feedback_speed)&&now-s.low<std::chrono::milliseconds(150)&&now-s.odom<std::chrono::milliseconds(200)&&(moving||base_policy::waist_still(s.waist_speed));}
bool vision(const char*path){try{std::ifstream in(path);J j;in>>j;double age=seconds()-j.at("time").get<double>();return j.at("valid").get<bool>()&&age>=0&&age<.35;}catch(...){return false;}}
int main(int argc,char**argv){
 double arrival_radius=.06;bool continuous=false,planned=false,navgoal=false;
 bool probe=argc==2&&std::string(argv[1])=="--probe";
 if(argc==2&&std::string(argv[1])=="--check"){base_policy::validate(.02,0,0);std::cout<<"[BASE_CHECK] policy valid; no DDS initialized, motor_commands_sent=0\n";return 0;}
 if(!probe&&argc!=4){std::cerr<<"--probe or request.json vision-watch.json operator-permit.json\n";return 2;}
 double dx=0,dy=0,turn=0,requested_speed=base_policy::translation_speed,requested_turn_speed=base_policy::turn_command_speed,command_expiry=.12;
 try{if(!probe){std::ifstream in(argv[1]);J j;in>>j;dx=j.at("dx_m");dy=j.at("dy_m");turn=j.at("yaw_rad");requested_turn_speed=j.value("turn_speed_rad_s",base_policy::turn_command_speed);command_expiry=j.value("command_duration_s",.12);base_policy::validate_turn_test(requested_turn_speed,command_expiry);if(std::abs(turn)<.0001&&(std::abs(command_expiry-.12)>1e-6||std::abs(requested_turn_speed-base_policy::turn_command_speed)>1e-6))throw std::runtime_error("turn diagnostic options only apply to pure rotation");requested_speed=j.value("speed_m_s",base_policy::translation_speed);base_policy::validate_speed(requested_speed);navgoal=j.value("navigation_goal",false);planned=j.value("planned_translation",false);continuous=j.value("continuous_approach",false);
 if(planned){if(continuous||!std::isfinite(dx)||!std::isfinite(dy)||std::hypot(dx,dy)>.90001||std::hypot(dx,dy)<1e-6||std::abs(turn)>1e-6)throw std::runtime_error("invalid planned translation envelope");}
 if(continuous){if(!std::isfinite(dx)||dx<=0||dx>.90001||std::abs(dy)>1e-6||std::abs(turn)>1e-6)throw std::runtime_error("invalid continuous envelope");}
 else if(!planned&&!navgoal)base_policy::validate(dx,dy,turn);
 if(navgoal){goal_policy::validate(dx,dy,turn);arrival_radius=j.value("arrival_radius_m",.06);if(!std::isfinite(arrival_radius)||arrival_radius<.02||arrival_radius>.06)throw std::runtime_error("invalid arrival radius");}std::ifstream pin(argv[3]);J permit;pin>>permit;double age=seconds()-permit.at("confirmed_at").get<double>();if(!permit.at("operator_run").get<bool>()||age<0||age>300)throw std::runtime_error("operator RUN permit missing/expired");}
 ControllerLock arm;ControllerLock navigation("/tmp/g1_local_stance_velocity.lock");
 std::string velocity_lock=std::string(getenv("HOME"))+"/.local/state/guidebot/navigation/velocity.lock";ControllerLock legacy_velocity(velocity_lock.c_str());
 unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
 unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> ls("rt/lowstate");ls.InitChannel(low,1);
 unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_> os("rt/odommodestate");os.InitChannel(odom,1);
 unitree::robot::g1::LocoClient client;client.SetTimeout(.08f);client.Init();std::this_thread::sleep_for(std::chrono::milliseconds(800));int fsm=-1;int code=client.GetFsmId(fsm);int fsm_mode=-1,balance_mode=-1;int fm_code=client.GetFsmMode(fsm_mode),bm_code=client.GetBalanceMode(balance_mode);std::cout<<"[BASE_MODE] "<<J({{"fsm",fsm},{"fsm_return",code},{"fsm_mode",fsm_mode},{"fsm_mode_return",fm_code},{"balance_mode",balance_mode},{"balance_mode_return",bm_code}}).dump()<<std::endl;auto origin=snapshot();
 if(probe){std::cout<<J({{"x",origin.x},{"y",origin.y},{"yaw",origin.yaw},{"fsm",fsm},{"fsm_return",code},{"state_valid",valid(origin)},{"arms_down",origin.down},{"odom_age_s",std::chrono::duration<double>(Clock::now()-origin.odom).count()},{"low_age_s",std::chrono::duration<double>(Clock::now()-origin.low).count()},{"waist_rad",origin.waist},{"motor_commands_sent",0}}).dump()<<std::endl;std::cout.flush();std::_Exit(code==0&&base_policy::allowed_fsm(fsm)&&valid(origin)?0:2);}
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
 issue(!navgoal&&!vision(argv[2]),"vision_not_ready",true);
 if(!issues.empty()){
  J vision_state;try{std::ifstream in(argv[2]);in>>vision_state;}catch(...){vision_state=nullptr;}
  std::cout<<"[BASE_REJECT] "<<J({{"schema_version",1},{"phase","precheck"},{"motor_commands_sent",0},{"retryable",retryable},{"reasons",issues},{"vision",vision_state},{"fsm",fsm},{"speed_m_s",origin.velocity},{"gyro_rad_s",origin.gyro},{"waist_speed_rad_s",origin.waist_speed}}).dump()<<std::endl;
  std::cout.flush();std::_Exit(2);
 }
 std::signal(SIGINT,stop);std::signal(SIGTERM,stop);std::signal(SIGHUP,stop);prctl(PR_SET_PDEATHSIG,SIGTERM);pid_t parent=getppid();
 // Short robot-side command expiry bounds motion even if coordinator/native process dies.
 double angle=origin.yaw+origin.waist;double gx=origin.x+std::cos(angle)*dx-std::sin(angle)*dy,gy=origin.y+std::sin(angle)*dx+std::cos(angle)*dy,goal_yaw=origin.yaw+turn;
 double begin=seconds(),last=begin,last_mode=begin,last_report=begin;
 double best_goal_error=1e9,last_goal_progress=begin,last_goal_report=begin;int goal_corrections=0;
 double last_goal_yaw=origin.yaw,filtered_yaw_rate=0,turn_still_since=0;bool turn_braking=false;goal_policy::TurnResponse turn_response;goal_policy::AxisMove axis_move;axis_move.arrival_radius=arrival_radius;axis_move.component_tolerance=arrival_radius*.65;
 double vx=0,vy=0,wz=0,path_distance=0;State previous=origin;
 base_policy::BodyGyroGuard body_gyro;
 base_policy::BodySpeedGuard body_speed;
 base_policy::ArmsDownGuard arms_down_guard;
 bool reached=false,braking=false,settled=false,progress=false;double still_since=0;
 std::string failure;std::ofstream trace(std::string(argv[1])+".telemetry.jsonl");
 auto diagnostics=[&](const State&s){auto now=Clock::now();return J({{"elapsed_s",seconds()-begin},{"low_age_s",std::chrono::duration<double>(now-s.low).count()},{"odom_age_s",std::chrono::duration<double>(now-s.odom).count()},{"arms_down",s.down},{"pr_mode",s.pr_mode},{"keys",s.keys},{"tilt_rad",s.tilt},{"gyro_rad_s",s.gyro},{"gyro_xyz_rad_s",s.gyro_axes},{"waist_rad",s.waist},{"waist_speed_rad_s",s.waist_speed},{"speed_m_s",s.velocity},{"x",s.x},{"y",s.y},{"yaw",s.yaw},{"command",{vx,vy,wz}},{"braking",braking},{"path_distance_m",path_distance}});};
 std::cout<<"[BASE_BEGIN] "<<J({{"dx_m",dx},{"dy_m",dy},{"yaw_rad",turn},{"command_duration_s",command_expiry},{"translation_speed_m_s",requested_speed},{"waist_step_change_limit_rad",base_policy::waist_step_change_limit},{"waist_center_required",false},{"gyro_soft_rad_s",base_policy::gyro_soft_limit},{"gyro_soft_hold_s",base_policy::gyro_soft_duration},{"gyro_hard_rad_s",base_policy::gyro_hard_limit},{"turn_command_rad_s",requested_turn_speed},{"arms_down_hold_s",.120},{"speed_soft_m_s",.40},{"speed_soft_hold_s",.080},{"speed_hard_m_s",.60}}).dump()<<std::endl;
 try{while(!stopped&&getppid()==parent){double now=seconds(),dt=now-last;last=now;auto s=snapshot();
  path_distance+=std::hypot(s.x-previous.x,s.y-previous.y);previous=s;
  auto info=diagnostics(s);trace<<info.dump()<<"\n";trace.flush();
  if(now-last_report>.25){std::cout<<"[BASE_FEEDBACK] "<<info.dump()<<std::endl;last_report=now;}
  if(now-begin>(navgoal?30.:((continuous||planned)?12.:5.)))throw std::runtime_error(navgoal?"fixed-goal navigation timeout (30s)":"base step timeout");
  if(dt>.15)throw std::runtime_error("control loop stalled (>150ms)");
  if(body_speed.stop(now,s.velocity))throw std::runtime_error("base speed guard (0.40m/s for80ms or0.60m/s immediate): "+info.dump());
  if(body_gyro.stop(now,s.gyro))throw std::runtime_error("body angular speed guard (0.45rad/s for200ms or0.65rad/s immediate): "+info.dump());
  if(arms_down_guard.stop(now,s.down))throw std::runtime_error("arms-down gait envelope absent for120ms: "+info.dump());
  if(!valid(s,true))throw std::runtime_error("robot moving-state guard: "+info.dump());
  if(!base_policy::waist_step_ok(origin.waist,s.waist))throw std::runtime_error("waist changed over 0.12rad during base step: "+info.dump());
  bool target_current=vision(argv[2]);
  if(!navgoal&&!target_current){std::ifstream vin(argv[2]);std::string detail((std::istreambuf_iterator<char>(vin)),{});throw std::runtime_error("visual watchdog: "+detail);}
  if(now-last_mode>.4){int current=-1;if(client.GetFsmId(current)||current!=fsm)throw std::runtime_error("locomotion mode changed");last_mode=now;}
  if(navgoal){
   double ex=gx-s.x,ey=gy-s.y,ew=base_policy::wrap(goal_yaw-s.yaw),distance=std::hypot(ex,ey);
   double displacement=std::hypot(s.x-origin.x,s.y-origin.y),yaw_change=std::abs(base_policy::wrap(s.yaw-origin.yaw));
   auto reason=goal_policy::envelope(dx,dy,turn,displacement,yaw_change);
   if(!reason.empty())throw std::runtime_error(reason+": "+info.dump());
   if(now-last_goal_report>=.5){std::cout<<"[NAV_GOAL] "<<J({{"translation_floor_m_s",.25},{"latched_axis",axis_move.axis},{"axis_stopping",axis_move.stopping},{"target_visual_valid",target_current},{"target_visual_required_for_motion",false},{"remaining_m",distance},{"heading_error_rad",ew},{"net_displacement_m",displacement},{"raw_odom_path_m",path_distance},{"position_envelope_m",std::hypot(dx,dy)+.10},{"phase",braking?"settle":std::abs(ew)>.02617994?"heading":"translate"}}).dump()<<std::endl;last_goal_report=now;}
   double metric=distance+.2*std::abs(ew);
   if(metric<best_goal_error-.005){best_goal_error=metric;last_goal_progress=now;}
   if(now-last_goal_progress>10.)throw std::runtime_error("goal progress stalled for10s");
   if(goal_policy::arrived(distance,ew,arrival_radius)){braking=true;vx=vy=wz=0;}
   else if(!braking){
    double yaw_rate=base_policy::wrap(s.yaw-last_goal_yaw)/std::max(.001,dt);last_goal_yaw=s.yaw;
    filtered_yaw_rate=.7*filtered_yaw_rate+.3*yaw_rate;
    auto command=axis_move.update(now,ex,ey,ew,s.yaw,s.velocity<.025&&s.gyro<.10);
    if(axis_move.stopping)vx=vy=wz=0;
    if(!turn_braking&&std::abs(ew)>.02617994&&goal_policy::turn_brake(ew,filtered_yaw_rate)){turn_braking=true;turn_still_since=0;std::cout<<"[TURN_BRAKE] 提前停止转向，等待实测停稳后再判断剩余角度。"<<std::endl;}
    if(turn_braking){
     command={0.,0.,0.};vx=vy=wz=0;
     if(s.gyro<.10&&s.velocity<.025){if(turn_still_since==0)turn_still_since=now;}else turn_still_since=0;
     if(turn_still_since>0&&now-turn_still_since>=.6){turn_braking=false;filtered_yaw_rate=0;}
    }
    vx+=base_policy::limit(command[0]-vx,.6*dt);vy+=base_policy::limit(command[1]-vy,.6*dt);wz+=base_policy::limit(command[2]-wz,.4*dt);
   }
   if(braking){
    vx=vy=wz=0;
    if(valid(s)&&s.velocity<.025&&s.gyro<.10){if(still_since==0)still_since=now;}else still_since=0;
    if(still_since>0&&now-still_since>=.6){
     reached=goal_policy::arrived(distance,ew,arrival_radius);
     if(!reached&&goal_corrections<2){++goal_corrections;braking=false;still_since=0;std::cout<<"[NAV_REFINE] 同一目标内修正停车偏差；次数="<<goal_corrections<<std::endl;}
     else{settled=true;if(!reached)failure="stopped outside fixed-goal tolerance; no arm handoff";break;}
    }
   }
   if(turn_response.failed(now,wz,s.yaw))throw std::runtime_error("turn command0.30rad/s has no measured yaw response for3s; check control ownership or locomotion interface");
   if(client.SetVelocity(vx,vy,wz,command_expiry))throw std::runtime_error("SetVelocity rejected");
   std::this_thread::sleep_for(std::chrono::milliseconds(40));continue;
  }
  double moved=std::hypot(s.x-origin.x,s.y-origin.y);if(moved>std::hypot(dx,dy)+.04||path_distance>std::hypot(dx,dy)+.12||std::abs(base_policy::wrap(s.yaw-origin.yaw))>.075)throw std::runtime_error("measured step displacement limit");
  double ex=gx-s.x,ey=gy-s.y,ew=base_policy::wrap(goal_yaw-s.yaw);
  bool turning=std::abs(turn)>.0001;
  double live_remaining=1e9;
  if(continuous){
   std::ifstream in(argv[2]);J live;in>>live;
   double forward=live.at("target_forward_m").get<double>(),lateral=live.at("target_lateral_m").get<double>();
   if(!std::isfinite(forward)||!std::isfinite(lateral)||std::abs(lateral)>.20||forward<.32||forward>2.0)throw std::runtime_error("live target outside continuous corridor");
   live_remaining=forward-.65;
  }
  double distance=std::hypot(dx,dy),remaining=turning?0:((gx-s.x)*(gx-origin.x)+(gy-s.y)*(gy-origin.y))/distance;
  if(continuous&&live_remaining<=base_policy::brake_distance(s.velocity))braking=true;
  if(!braking&&(turning?base_policy::brake_turn(ew):base_policy::brake_translation(remaining,distance-remaining,s.velocity))){
   braking=true;std::cout<<"[BASE_BRAKE] "<<J({{"remaining_m",remaining},{"forward_progress_m",distance-remaining},{"speed_m_s",s.velocity}}).dump()<<std::endl;
  }
  if(braking){
   vx=vy=wz=0;
   if(valid(s)&&s.velocity<.025&&s.gyro<.10){if(still_since==0)still_since=now;}else still_since=0;
   if(still_since>0&&now-still_since>=.6){
    settled=true;reached=base_policy::arrived(ex,ey,ew,turning);
    // Partial progress is accepted only after stopping; coordinator always remeasures/replans.
    double lateral=turning?0:std::abs((s.x-origin.x)*(gy-origin.y)-(s.y-origin.y)*(gx-origin.x))/distance;
    progress=!turning&&moved>=.005&&lateral<.025&&std::hypot(ex,ey)<distance-.005;
    if(!reached&&!progress)failure="stopped without useful progress; inspect telemetry";
    break;
   }
  }else{
   double tx=0,ty=0,tw=0;
   if(turning)tw=base_policy::turn_command(ew,requested_turn_speed);
   else {double ux=(gx-origin.x)/distance,uy=(gy-origin.y)/distance;tx=requested_speed*(std::cos(s.yaw)*ux+std::sin(s.yaw)*uy);ty=requested_speed*(-std::sin(s.yaw)*ux+std::cos(s.yaw)*uy);}
   vx+=base_policy::limit(tx-vx,.6*dt);vy+=base_policy::limit(ty-vy,.6*dt);wz+=base_policy::limit(tw-wz,.4*dt);
  }
  if(client.SetVelocity(vx,vy,wz,command_expiry))throw std::runtime_error("SetVelocity rejected");
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
 }}catch(const std::exception&e){failure=e.what();}
 vx=vy=wz=0;
 // Even on a guard failure, keep issuing zero and observe the actual stop.
 // Failure remains a failure: settling never authorizes arm handoff after an abort.
 double stop_begin=seconds(),last_stop_report=stop_begin,last_feedback_ok=stop_begin;
 int stop_return=0,stop_calls=0;bool stop_verified=false;auto stop_origin=snapshot();base_policy::StopWindow stop_window;
 while(true){
  int rc=client.SetVelocity(0,0,0,.12);++stop_calls;if(rc)stop_return=rc;
  std::this_thread::sleep_for(std::chrono::milliseconds(40));auto s=snapshot();double now=seconds();
  path_distance+=std::hypot(s.x-previous.x,s.y-previous.y);previous=s;
  auto info=diagnostics(s);info["phase"]="stop_verify";
  bool quiet=valid(s)&&s.velocity<.025&&s.gyro<.10;
  bool ready=stop_window.update(now,quiet);
  info["stop_wait_s"]=now-stop_begin;
  info["quiet_continuous_s"]=stop_window.since<0?0:now-stop_window.since;
  info["stop_thresholds"]={{"speed_m_s",.025},{"gyro_rad_s",.10},{"waist_speed_rad_s",.10},{"continuous_s",.60},{"timeout_s",15.}};
  info["unmet"]=J::array();
  if(s.velocity>=.025)info["unmet"].push_back("base_speed");
  if(s.gyro>=.10)info["unmet"].push_back("body_angular_speed");
  if(!base_policy::waist_still(s.waist_speed))info["unmet"].push_back("waist_speed");
  if(!s.down)info["unmet"].push_back("arms_down");
  if(!valid(s))info["unmet"].push_back("state_or_feedback");
  if(!ready)info["unmet"].push_back("continuous_quiet_duration");
  trace<<info.dump()<<"\n";trace.flush();
  if(now-last_stop_report>=1.){std::cout<<"[BASE_WAIT_STOP] "<<info.dump()<<std::endl;last_stop_report=now;}
  if((stopped||getppid()!=parent)&&stop_calls>=3)break;
  if(rc){failure="zero velocity rejected while waiting for stop";break;}
  auto stamp=Clock::now();
  bool fresh=stamp-s.low<std::chrono::milliseconds(150)&&stamp-s.odom<std::chrono::milliseconds(200);
  if(fresh)last_feedback_ok=now;
  if(now-last_feedback_ok>1.){failure="stop verification feedback missing over1s: "+info.dump();break;}
  if(!s.finite||!s.pr_mode||s.keys!=0||s.tilt>=.10||s.gyro>=base_policy::gyro_hard_limit||s.velocity>=.60||!std::isfinite(s.x)||!std::isfinite(s.y)||!std::isfinite(s.yaw)||!std::isfinite(s.velocity)){failure="stop verification state fault: "+info.dump();break;}
  if(std::hypot(s.x-stop_origin.x,s.y-stop_origin.y)>.08||std::abs(base_policy::wrap(s.yaw-stop_origin.yaw))>.10){failure="drift while zero velocity: "+info.dump();break;}
  if(ready&&stop_return==0){stop_verified=true;break;}
  if(now-stop_begin>=15.){failure="stop verification timeout (15s): "+info.dump();break;}

 }

 settled=stop_verified&&stop_return==0;
 if(!settled&&failure.empty())failure="stop/waist-stability verification failed; arm handoff blocked";
 auto end=previous;std::cout<<"[BASE_END] "<<J({{"reached",reached},{"settled",settled},{"stop_return",stop_return},{"progress",progress},{"path_distance_m",path_distance},{"elapsed_s",seconds()-begin},{"final_state",diagnostics(end)},{"actual_distance_m",std::hypot(end.x-origin.x,end.y-origin.y)},{"actual_yaw_rad",base_policy::wrap(end.yaw-origin.yaw)},{"reason",failure},{"cancelled",bool(stopped)}}).dump()<<std::endl;
 // Dedicated one-shot process: all zero-command/stop verification and logs are
 // complete. Avoid the deployed CycloneDDS subscriber destructor callback race.
 // Kernel process cleanup releases DDS sockets and controller lock descriptors.
 trace.close();std::cout.flush();std::cerr.flush();
 std::_Exit((reached||progress)&&settled&&failure.empty()&&!stopped?0:2);
 }catch(const std::exception&e){std::cerr<<"[BASE_REJECT] "<<e.what()<<std::endl;return 2;}
}
