#include "../native/press_trial.hpp"
#include <iostream>
#include <limits>
using namespace press_trial;
void require(bool value){if(!value)throw std::runtime_error("press trial test failed");}
int main(){
 Pose hover{},contact{};contact[8]=.005;
 require(valid(hover,contact));require(!valid(hover,hover));
 auto invalid=contact;invalid[8]=.03;require(!valid(hover,invalid));
 invalid=contact;invalid[6]=.005;require(!valid(hover,invalid));
 invalid=contact;invalid[8]=std::numeric_limits<double>::quiet_NaN();require(!valid(hover,invalid));
 require(!can_execute(false,true,true,hover,contact,hover,hover));
 require(!can_execute(true,false,true,hover,contact,hover,hover));
 require(!can_execute(true,true,false,hover,contact,hover,hover));
 require(can_execute(true,true,true,hover,contact,hover,hover));
 auto away=hover;away[5]=.07;require(!can_arm(true,true,hover,contact,hover,away));
 require(!can_arm(true,true,hover,contact,contact,hover));
 Pulse pulse;pulse.begin(hover,contact,0);
 for(int i=0;i<=450;++i){auto q=pulse.sample(i*.01);require(q[8]>=0&&q[8]<=.00500001);}
 require(!pulse.active());require(close(pulse.sample(5),hover));
 pulse.begin(hover,contact,0);auto halfway=pulse.sample(1);
 pulse.retreat(halfway,hover,1);require(close(pulse.sample(1),halfway));require(close(pulse.sample(3.1),hover));
 std::cout<<"Press tests passed: endpoint bounds, required teaching/arming, measured pose gate, bounded pulse and retreat. No DDS.\n";
}
