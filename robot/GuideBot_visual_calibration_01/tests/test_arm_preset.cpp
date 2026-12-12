#include "../native/arm_preset_plan.hpp"
#include <cassert>
#include <iostream>
int main(){
 arm_preset::Pose start{};start[5]=.25;start[8]=.77;auto end=start;end[5]-=1.22;end[6]+=.08;end[8]=.175;auto measured=end;measured[5]+=.08;
 nlohmann::json d={{"schema_version",1},{"sdk_joint_indices",arm_preset::order},{"command_path_rad",std::vector<arm_preset::Pose>{start,end}},{"measured_end_rad",measured}};
 auto p=arm_preset::parse(d);assert(arm_preset::start_matches(p,start));auto wrong=start;wrong[5]+=.1;assert(!arm_preset::start_matches(p,wrong));
 auto route=arm_preset::expand(p);for(size_t i=1;i<route.size();++i)assert(wall_130_motion::difference(route[i-1],route[i])<=.0800001);
 auto bad=d;bad["command_path_rad"][1][0]=.1;bool rejected=false;try{arm_preset::parse(bad);}catch(...){rejected=true;}assert(rejected);
 bad=d;bad["measured_end_rad"][5]=1.;rejected=false;try{arm_preset::parse(bad);}catch(...){rejected=true;}assert(rejected);
 std::cout<<"Preset schema/axis limits, immutable other axes, endpoint evidence, start mismatch and replay substeps passed. No DDS.\n";
}
