#pragma once
#include <nlohmann/json.hpp>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
class ServoIPC {
public:
 using Json=nlohmann::json;
 explicit ServoIPC(std::string path=""){
  path_=path.empty()?"/tmp/guidebot_elevator_servo_"+std::to_string(getuid())+".sock":path;
  if(path_.size()>=sizeof(sockaddr_un{}.sun_path))throw std::runtime_error("servo endpoint path too long");
  struct stat old{};
  if(lstat(path_.c_str(),&old)==0){
   if(!S_ISSOCK(old.st_mode)||old.st_uid!=getuid())throw std::runtime_error("foreign/non-socket servo endpoint exists");
   int probe=socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC,0);sockaddr_un address{};address.sun_family=AF_UNIX;std::strncpy(address.sun_path,path_.c_str(),sizeof(address.sun_path)-1);
   int connected=connect(probe,reinterpret_cast<sockaddr*>(&address),sizeof(address));int error=errno;close(probe);
   if(connected==0||error!=ECONNREFUSED)throw std::runtime_error("another servo endpoint is active");
   if(unlink(path_.c_str())!=0)throw std::runtime_error("cannot remove owned stale endpoint");
  }
  fd_=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  if(fd_<0)throw std::runtime_error("cannot create servo IPC");
  sockaddr_un address{};address.sun_family=AF_UNIX;std::strncpy(address.sun_path,path_.c_str(),sizeof(address.sun_path)-1);
  if(bind(fd_,reinterpret_cast<sockaddr*>(&address),sizeof(address))!=0){close(fd_);fd_=-1;throw std::runtime_error("cannot bind servo IPC");}
  chmod(path_.c_str(),0600);lstat(path_.c_str(),&created_);
 }
 ~ServoIPC(){if(fd_>=0)close(fd_);struct stat now{};if(lstat(path_.c_str(),&now)==0&&now.st_ino==created_.st_ino&&now.st_dev==created_.st_dev)unlink(path_.c_str());}
 template<class Callback> void poll(Callback callback){
  char buffer[8193];sockaddr_un client{};socklen_t length=sizeof(client);
  auto size=recvfrom(fd_,buffer,sizeof(buffer),MSG_DONTWAIT,reinterpret_cast<sockaddr*>(&client),&length);
  if(size<0)return;
  Json answer,request;
  try{if(size>8192)throw std::runtime_error("request too large");request=Json::parse(buffer,buffer+size);answer=callback(request);}
  catch(const std::exception& error){answer={{"ok",false},{"error",error.what()}};}
  if(request.is_object()&&request.contains("request_id"))answer["request_id"]=request["request_id"];
  std::string encoded=answer.dump();sendto(fd_,encoded.data(),encoded.size(),MSG_DONTWAIT,reinterpret_cast<sockaddr*>(&client),length);
 }
private:int fd_=-1;std::string path_;struct stat created_{};
};
