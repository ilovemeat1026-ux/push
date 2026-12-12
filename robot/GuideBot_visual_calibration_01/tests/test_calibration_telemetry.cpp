#include "../native/calibration_telemetry.hpp"
#include <cassert>
#include <cerrno>
#include <signal.h>
int main(){
 signal(SIGPIPE,SIG_IGN);int fds[2];assert(pipe(fds)==0);fcntl(fds[1],F_SETFL,O_NONBLOCK);
 char buffer[4096]{};while(write(fds[1],buffer,sizeof(buffer))>0){}assert(errno==EAGAIN);
 std::array<double,10> q{};auto began=std::chrono::steady_clock::now();
 {visual_calibration::Telemetry t(fds[1]);for(int i=0;i<10000;++i)t.submit("ready",q,q,1.);}
 assert(std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()<1.);
 close(fds[0]);close(fds[1]);assert(pipe(fds)==0);
 {visual_calibration::Telemetry t(fds[1]);t.submit("0:step",q,q,2.);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));fcntl(fds[0],F_SETFL,O_NONBLOCK);
  auto n=read(fds[0],buffer,sizeof(buffer));assert(n>0);std::string s(buffer,n);assert(s.find("0:step")!=std::string::npos);assert(s.find("sampled_monotonic")!=std::string::npos);
 }
 close(fds[0]);close(fds[1]);
}
