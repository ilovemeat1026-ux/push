#pragma once
#include <algorithm>
namespace smooth_acquire {
constexpr double duration=4.;
inline double weight(double progress){const double t=std::max(0.,std::min(1.,progress));return t*t*(3.-2.*t);}
}
