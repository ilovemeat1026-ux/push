#include "../native/working_pose_plan.hpp"
#include <cassert>
#include <iostream>
using namespace working_pose_plan;
int main(){
 nlohmann::json j={{"sdk_joint_order",{22,23,24,25,26}},{"start_right_q_rad",{0.,-.3,.08,.77,0.}},
 {"working_pose_q_rad",{-.1,-.3,.08,.87,0.}},{"stages",nlohmann::json::array({{{"right_q_rad",{-.1,-.3,.08,.87,0.}},{"duration_s",2.},{"settle_s",.3}}})}};
 auto rejected=[](const nlohmann::json& value){try{validate(value);return false;}catch(...){return true;}};
 assert(rejected(j));
 for(const char* key:{"model_verified_by_operator","tcp_verified_by_operator","collision_path_reviewed","physical_trial_approved"})j[key]=true;
 auto p=validate(j);assert(p.stages.size()==1);assert(start_matches(p,p.start,{}));
 auto bad=j;bad["stages"][0]["duration_s"]=.1;assert(rejected(bad));
 bad=j;bad["stages"][0]["right_q_rad"][0]=-.5;assert(rejected(bad));
 bad=j;bad["sdk_joint_order"]={22,23,25,24,26};assert(rejected(bad));
 Pose away=p.start;away[0]=.2;assert(!start_matches(p,away,{}));
 std::cout<<"Working pose tests passed: unreviewed plans blocked, joint order, segment timing/size, endpoints and starting pose. No DDS.\n";
}
