// Read-only subscriber: deliberately no publisher or LowCmd dependency.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <nlohmann/json.hpp>
#include <mutex>
#include <thread>
#include <chrono>
#include <iostream>
#include <csignal>
volatile std::sig_atomic_t stopped=0;void stop(int){stopped=1;}
std::mutex mu; nlohmann::json snapshot;unsigned count=0;
void receive(const void* ptr){const auto& msg=*static_cast<const unitree_hg::msg::dds_::LowState_*>(ptr);nlohmann::json motors=nlohmann::json::array();for(size_t i=0;i<msg.motor_state().size();++i){const auto& m=msg.motor_state()[i];motors.push_back({{"index",i},{"q",m.q()},{"dq",m.dq()},{"mode",m.mode()}});}std::lock_guard<std::mutex> guard(mu);snapshot={{"sampled_monotonic",std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()},{"imu_rpy",msg.imu_state().rpy()},{"mode_pr",msg.mode_pr()},{"motor_slots",motors},{"motor_commands_sent",0}};++count;}
int main(){std::signal(SIGINT,stop);std::signal(SIGTERM,stop);std::signal(SIGPIPE,stop);unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> sub("rt/lowstate");sub.InitChannel(receive,1);while(!stopped){nlohmann::json copy;{std::lock_guard<std::mutex> guard(mu);if(count)copy=snapshot;}if(!copy.is_null())std::cout<<copy.dump()<<std::endl;std::this_thread::sleep_for(std::chrono::milliseconds(25));}sub.CloseChannel();}
