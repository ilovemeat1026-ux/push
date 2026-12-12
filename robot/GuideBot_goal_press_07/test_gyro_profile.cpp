#include "base_policy.hpp"
#include <cassert>
#include <limits>
#include <iostream>
int main(){
 base_policy::BodyGyroGuard g;
 assert(!g.stop(0,.529));assert(!g.stop(.12,.529));assert(!g.stop(.13,.1));
 assert(!g.stop(1,.529));assert(!g.stop(1.19,.529));assert(g.stop(1.201,.529));
 base_policy::BodyGyroGuard hard;assert(hard.stop(0,.65));
 base_policy::BodyGyroGuard below;assert(!below.stop(0,.44));assert(!below.stop(10,.44));
 base_policy::BodyGyroGuard invalid;assert(invalid.stop(0,std::numeric_limits<double>::quiet_NaN()));
 base_policy::BodySpeedGuard speed;assert(speed.stop(0,.60));
 std::cout<<"Gyro short spike, persistent overload, immediate limit, invalid feedback and unchanged speed guard tests passed; no DDS.\n";
}
