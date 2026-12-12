#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace preset_replay_timing {
constexpr double speed_rad_s=.07;
inline double duration(double distance){if(!std::isfinite(distance)||distance<0)throw std::runtime_error("invalid replay distance");return std::max(.35,distance/speed_rad_s);}
}
