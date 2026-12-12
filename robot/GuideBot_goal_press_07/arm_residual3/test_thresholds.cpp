#include "contact_guard_quick_r3.hpp"
#include <cassert>
#include <iostream>
int main(){using A=ContactGuardR2::A;A z{},t{},g{},e{};ContactGuardR2 c;c.baseline(z,z,z);t[0]=2.5;assert(!c.update(1,t,z,z).stop);assert(!c.update(2,t,z,z).stop);t[0]=3.;assert(c.update(3,t,z,z).hard);c.baseline(z,z,z);t[0]=2.6;g[0]=-.4;assert(!c.update(4,t,g,z).stop);assert(c.update(4.13,t,g,z).stop);c.baseline(z,z,z);e[0]=.05;assert(c.update(5,z,z,e).tracking);std::cout<<"Threshold and tracking checks passed; no DDS or motion.\n";}
