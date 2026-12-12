// Read-only subscriber: deliberately no publisher or LowCmd dependency.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <nlohmann/json.hpp>
#include <mutex>
#include <thread>
#include <chrono>
#include <iostream>
std::mutex mu; nlohmann::json snapshot;unsigned count=0;
void receive(const void* ptr){const auto& msg=*static_cast<const unitree_hg::msg::dds_::LowState_*>(ptr);nlohmann::json motors=nlohmann::json::array();for(size_t i=0;i<msg.motor_state().size();++i){const auto& m=msg.motor_state()[i];motors.push_back({{"index",i},{"q",m.q()},{"dq",m.dq()},{"mode",m.mode()}});}std::lock_guard<std::mutex> guard(mu);snapshot={{"imu_rpy",msg.imu_state().rpy()},{"mode_pr",msg.mode_pr()},{"motor_slots",motors},{"motor_commands_sent",0}};++count;}
int main(){unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> sub("rt/lowstate");sub.InitChannel(receive,1);std::this_thread::sleep_for(std::chrono::seconds(3));sub.CloseChannel();std::lock_guard<std::mutex> guard(mu);if(count==0){std::cerr<<"No lowstate received; no commands sent\n";return 2;}snapshot["samples"]=count;std::cout<<snapshot.dump(2)<<std::endl;}
