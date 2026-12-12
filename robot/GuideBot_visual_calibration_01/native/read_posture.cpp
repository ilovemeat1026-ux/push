// Read-only posture snapshot; never publishes or switches robot modes.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <mutex>
#include <thread>
#include <chrono>
#include <iostream>
#include <ctime>
using State=unitree_hg::msg::dds_::LowState_;
std::mutex mutex;State latest;int count=0;
void receive(const void* raw){std::lock_guard<std::mutex> lock(mutex);latest=*static_cast<const State*>(raw);++count;}
int main(){unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");unitree::robot::ChannelSubscriber<State> sub("rt/lowstate");sub.InitChannel(receive,1);
 std::this_thread::sleep_for(std::chrono::seconds(2));State s;int n;{std::lock_guard<std::mutex> lock(mutex);s=latest;n=count;}
 if(!n){std::cerr<<"no lowstate";return 1;}
 std::cout<<"{\"read_only\":true,\"unix_time\":"<<std::time(nullptr)<<",\"samples\":"<<n<<",\"mode_pr\":"<<int(s.mode_pr())<<",\"q_rad\":[";
 for(int i=0;i<29;++i){if(i)std::cout<<",";std::cout<<s.motor_state()[i].q();}
 std::cout<<"],\"rpy\":[";for(int i=0;i<3;++i){if(i)std::cout<<",";std::cout<<s.imu_state().rpy()[i];}
 std::cout<<"]}"<<std::endl;
}
