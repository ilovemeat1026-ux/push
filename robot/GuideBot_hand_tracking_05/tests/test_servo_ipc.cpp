#include "../native/servo_ipc.hpp"
#include <thread>
#include <atomic>
#include <iostream>
#include <cassert>
int main(){
 std::string server_path="/tmp/guidebot_servo_test_"+std::to_string(getpid())+".sock";
 std::string client_path=server_path+"_c";
 {
  ServoIPC server(server_path);
  struct stat mode{};assert(stat(server_path.c_str(),&mode)==0);assert((mode.st_mode&0777)==0600);
  bool rejected=false;try{ServoIPC duplicate(server_path);}catch(...){rejected=true;}assert(rejected);
  int client=socket(AF_UNIX,SOCK_DGRAM,0);assert(client>=0);
  sockaddr_un local{};local.sun_family=AF_UNIX;std::strncpy(local.sun_path,client_path.c_str(),sizeof(local.sun_path)-1);
  assert(bind(client,reinterpret_cast<sockaddr*>(&local),sizeof(local))==0);
  sockaddr_un remote{};remote.sun_family=AF_UNIX;std::strncpy(remote.sun_path,server_path.c_str(),sizeof(remote.sun_path)-1);
  std::string payload="{\"method\":\"hello\",\"request_id\":42}";
  sendto(client,payload.data(),payload.size(),0,reinterpret_cast<sockaddr*>(&remote),sizeof(remote));
  server.poll([](const ServoIPC::Json& value){return ServoIPC::Json{{"ok",true},{"method",value.at("method")}};});
  char response[1024];auto length=recv(client,response,sizeof(response),0);assert(length>0);
  auto parsed=ServoIPC::Json::parse(response,response+length);assert(parsed["request_id"]==42&&parsed["ok"]==true);
  payload="not json";sendto(client,payload.data(),payload.size(),0,reinterpret_cast<sockaddr*>(&remote),sizeof(remote));
  server.poll([](const ServoIPC::Json&){return ServoIPC::Json{{"ok",true}};});
  length=recv(client,response,sizeof(response),0);parsed=ServoIPC::Json::parse(response,response+length);assert(parsed["ok"]==false);
  close(client);unlink(client_path.c_str());
 }
 assert(access(server_path.c_str(),F_OK)!=0);
 std::cout<<"Servo IPC tests passed: local permissions, duplicate refusal, request correlation, malformed JSON rejection and cleanup. No DDS.\n";
}
