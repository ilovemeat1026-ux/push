#pragma once
#include <array>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <fcntl.h>
namespace visual_calibration {
// No serialization, terminal output, pipe writes, or waiting on the control thread.
class Telemetry {
 struct Snapshot {std::array<double,10> measured{},command{};std::array<char,32> phase{};double stamp=0;std::uint64_t generation=0;};
 int fd_;std::mutex mutex_;Snapshot latest_;std::atomic<bool> stopped_{false};std::thread worker_;
 void run(){
  std::uint64_t sent=0;
  while(!stopped_){
   Snapshot current;{std::lock_guard<std::mutex> lock(mutex_);current=latest_;}
   if(current.generation!=sent){
    sent=current.generation;
    std::ostringstream out;out<<std::setprecision(17)<<"{\"phase\":\""<<current.phase.data()<<"\",\"sampled_monotonic\":"<<current.stamp<<",\"measured\":[";
    for(size_t i=0;i<10;++i){if(i)out<<',';out<<current.measured[i];}
    out<<"],\"command\":[";for(size_t i=0;i<10;++i){if(i)out<<',';out<<current.command[i];}out<<"]}\n";
    auto message=out.str();
    // A full pipe drops this report. A delayed reader must never block arm commands.
    if(message.size()<=4096){const auto ignored=write(fd_,message.data(),message.size());(void)ignored;}
   }
   std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
 }
 public:
 explicit Telemetry(int fd):fd_(fd){if(fd_<3||fcntl(fd_,F_SETFL,O_NONBLOCK)<0)throw std::runtime_error("telemetry pipe unavailable");worker_=std::thread([this]{run();});}
 bool submit(const std::string& phase,const std::array<double,10>& measured,const std::array<double,10>& command,double stamp){
  std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);if(!lock.owns_lock())return false;
  latest_.measured=measured;latest_.command=command;latest_.stamp=stamp;
  latest_.phase.fill(0);std::memcpy(latest_.phase.data(),phase.data(),std::min(phase.size(),latest_.phase.size()-1));++latest_.generation;return true;
 }
 ~Telemetry(){stopped_=true;if(worker_.joinable())worker_.join();}
};
}
