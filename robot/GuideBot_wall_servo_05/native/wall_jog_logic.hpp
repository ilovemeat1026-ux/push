#pragma once
#include <algorithm>
#include <cmath>
#include <string>
struct JogPlan { bool move=false; double shoulder=0,elbow=0,roll=0; };
inline JogPlan plan_jog(const std::string& key,double shoulder,double elbow,double roll=0){
 JogPlan result;result.shoulder=shoulder;result.elbow=elbow;result.roll=roll;
 if(!std::isfinite(shoulder)||!std::isfinite(elbow)||!std::isfinite(roll))return result;
 if(key=="n")result.shoulder-=.005;
 else if(key=="m")result.shoulder+=.005;
 else if(key=="f")result.elbow+=.005;
 else if(key=="v")result.elbow-=.005;
 else if(key=="u")result.shoulder-=.03;
 else if(key=="d")result.shoulder+=.03;
 else if(key=="b")result.elbow+=.03;
 else if(key=="s")result.elbow-=.03;
 else if(key=="i")result.roll+=.02;
 else if(key=="o")result.roll-=.02;
 else return result;
 if(result.shoulder<-1.90-1e-8||result.shoulder>1e-8||result.elbow< -1e-8||result.elbow>.90+1e-8||result.roll<-.04-1e-8||result.roll>.08+1e-8)return result;
 result.shoulder=std::min(0.,std::max(-1.90,result.shoulder));
 result.elbow=std::min(.90,std::max(0.,result.elbow));result.roll=std::min(.08,std::max(-.04,result.roll));result.move=true;return result;
}
