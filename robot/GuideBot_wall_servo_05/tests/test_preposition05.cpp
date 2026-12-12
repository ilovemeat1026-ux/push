#include "preposition05.hpp"
#include <cassert>
int main(){double out=0;assert(preposition05::target(-.9,-.9,true,out));assert(std::abs(out+.93)<1e-9);double current=-.9;for(int i=0;i<10;++i){if(preposition05::target(current,-.9,true,out))current=out;}assert(std::abs(current+1.075)<1e-9);assert(!preposition05::target(current,-.9,true,out));assert(preposition05::target(current,-.9,false,out));assert(out>current);assert(!preposition05::target(NAN,-.9,true,out));}
