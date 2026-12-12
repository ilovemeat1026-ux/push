#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace press_quick {
inline double transit(double delta){if(!std::isfinite(delta)||delta<0)throw std::runtime_error("invalid transit delta");return std::max(.06,delta/.16);}
inline double retract(double delta,bool near_wall){if(!std::isfinite(delta)||delta<0)throw std::runtime_error("invalid return delta");return std::max(.08,delta/(near_wall?.03:.16));}
}
