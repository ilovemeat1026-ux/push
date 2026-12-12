#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <vector>
#include <fstream>
#include <cmath>
#include <stdexcept>
#include "wall_130_motion.hpp"
namespace arm_preset {
using Pose=std::array<double,10>;
const std::array<int,10> order{{15,16,17,18,19,22,23,24,25,26}};
const Pose lo{{-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-3.0892,-2.2515,-2.618,-1.0472,-1.97222}};
const Pose hi{{2.6704,2.2515,2.618,2.0944,1.97222,2.6704,1.5882,2.618,2.0944,1.97222}};
struct Plan {std::vector<Pose> points;Pose measured_end{};};
inline Plan parse(const nlohmann::json& d){
 if(d.at("schema_version")!=1||d.at("sdk_joint_indices").get<std::array<int,10>>()!=order)throw std::runtime_error("preset schema/joint mapping mismatch");
 Plan p;p.points=d.at("command_path_rad").get<std::vector<Pose>>();p.measured_end=d.at("measured_end_rad").get<Pose>();
 if(p.points.size()<2||p.points.size()>1024)throw std::runtime_error("invalid preset path length");
 const auto& start=p.points.front();
 for(const auto& q:p.points)for(size_t i=0;i<10;++i){
  if(!std::isfinite(q[i])||q[i]<lo[i]||q[i]>hi[i])throw std::runtime_error("preset target outside model limits");
  if((i<5||i==9)&&std::abs(q[i]-start[i])>1e-6)throw std::runtime_error("preset changes a non-teaching axis");
 }
 for(size_t i=0;i<10;++i)if(!std::isfinite(p.measured_end[i])||std::abs(p.measured_end[i]-p.points.back()[i])>.100001)throw std::runtime_error("preset endpoint tracking not confirmed");
 return p;
}
inline Plan load(const std::string& path){std::ifstream f(path);if(!f)throw std::runtime_error("preset file missing");nlohmann::json d;f>>d;return parse(d);}
inline bool start_matches(const Plan& p,const Pose& q){for(size_t i=0;i<10;++i)if(!std::isfinite(q[i])||std::abs(q[i]-p.points.front()[i])>.08)return false;return true;}
inline std::vector<Pose> expand(const Plan& p){
 std::vector<Pose> route{p.points.front()};
 for(size_t i=1;i<p.points.size();++i){int budget=100;
  while(wall_130_motion::difference(route.back(),p.points[i])>1e-6){if(--budget<0||route.size()>2048)throw std::runtime_error("preset path too long");route.push_back(wall_130_motion::segment(route.back(),p.points[i]));}
 }
 return route;
}
}
