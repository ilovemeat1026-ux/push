#include "../native/wall_raise_plan.hpp"
#include <cassert>
#include <iostream>
int main(){
 wall_raise::Pose start{};start[5]=.255;start[8]=.77;auto observation=start;observation[5]-=.55;observation[8]+=.4;
 auto points=wall_raise::plan(start,observation);assert(points.size()>5);auto previous=observation;
 for(auto point:points){double seconds=wall_raise::duration(previous,point);
  for(size_t i=0;i<10;++i){assert(std::abs(point[i]-previous[i])<=.100001);assert(std::abs(point[i]-previous[i])/seconds<=.060001);if(i!=5&&i!=8)assert(point[i]==start[i]);}
  previous=point;
 }
 assert(std::abs(previous[5]-(start[5]-1.5707963267948966))<1e-8);assert(std::abs(previous[8]-start[8]-.65)<1e-8);
 start[0]=NAN;bool rejected=false;try{wall_raise::plan(start,observation);}catch(...){rejected=true;}assert(rejected);
 std::cout<<"Automatic raise plan: staged step/speed caps, shoulder/elbow endpoint, other axes unchanged, invalid state rejected. No DDS.\n";
}
