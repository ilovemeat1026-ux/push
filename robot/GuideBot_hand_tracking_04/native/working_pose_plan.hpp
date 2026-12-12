#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <vector>
#include <fstream>
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace working_pose_plan {
using Pose=std::array<double,5>;
struct Stage{Pose right{};double duration=0,settle=0;};
struct Plan{Pose start{},goal{};std::vector<Stage> stages;std::array<double,12> legs{};bool has_stance=false;};
inline Plan validate(const nlohmann::json& json){
 for(const char* field:{"model_verified_by_operator","tcp_verified_by_operator","collision_path_reviewed","physical_trial_approved"})
  if(!json.value(field,false))throw std::runtime_error(std::string("working pose not reviewed: ")+field);
 if(json.at("sdk_joint_order").get<std::vector<int>>()!=std::vector<int>{22,23,24,25,26})throw std::runtime_error("working pose joint order mismatch");
 Plan plan;plan.start=json.at("start_right_q_rad").get<Pose>();plan.goal=json.at("working_pose_q_rad").get<Pose>();
 auto prior=plan.start;double total=0;
 const Pose lower{{-2.35,-.6,-.4,.1,-.3}},upper{{.6,.4,.4,2.02,.3}};
 for(const auto& entry:json.at("stages")){
  Stage stage;stage.right=entry.at("right_q_rad").get<Pose>();stage.duration=entry.at("duration_s").get<double>();stage.settle=entry.value("settle_s",.3);
  if(!std::isfinite(stage.duration)||stage.duration<1||stage.duration>8||!std::isfinite(stage.settle)||stage.settle<0||stage.settle>2)throw std::runtime_error("invalid working stage timing");
  for(size_t i=0;i<5;++i){
   double q=stage.right[i],difference=std::abs(q-prior[i]);
   if(!std::isfinite(q)||q<lower[i]||q>upper[i]||difference>.13||difference/stage.duration>.061)throw std::runtime_error("working stage exceeds angle/step/speed envelope");
  }
  total+=stage.duration+stage.settle;plan.stages.push_back(stage);prior=stage.right;
 }
 if(plan.stages.empty()||plan.stages.size()>40||total>85)throw std::runtime_error("working path size/time invalid");
 for(size_t i=0;i<5;++i)if(!std::isfinite(plan.start[i])||!std::isfinite(plan.goal[i])||std::abs(prior[i]-plan.goal[i])>1e-5)throw std::runtime_error("working endpoint mismatch");
 if(json.contains("stance_q_rad")){plan.legs=json.at("stance_q_rad").get<std::array<double,12>>();plan.has_stance=true;for(auto q:plan.legs)if(!std::isfinite(q))throw std::runtime_error("invalid stance");}
 return plan;
}
inline Plan load(const char* path){std::ifstream stream(path);if(!stream)throw std::runtime_error("working pose plan file missing");nlohmann::json json;stream>>json;return validate(json);}
inline bool start_matches(const Plan& plan,const Pose& measured,const std::array<double,12>& legs){
 for(size_t i=0;i<5;++i)if(!std::isfinite(measured[i])||std::abs(measured[i]-plan.start[i])>.08)return false;
 if(plan.has_stance)for(size_t i=0;i<12;++i)if(!std::isfinite(legs[i])||std::abs(legs[i]-plan.legs[i])>.08)return false;
 return true;
}
}
