#include "../native/balance_transient_guard.hpp"
#include <cassert>
#include <cstring>
int main(){
 using Decision=acquire_guard::Decision;std::array<double,12> q{};
 balanced_guard::Settling replay;
 assert(replay.update(0,.244726,.0394,q)==Decision::Hold);
 q[6]=.0003;assert(replay.update(.002,.254164,.0394,q)==Decision::Hold);
 q[6]=.0005;assert(replay.update(.00307584,.256322,.0394,q)==Decision::Hold);
 assert(replay.update(.0042,.14,.02,q)==Decision::Hold);
 assert(replay.update(.205,.14,.02,q)==Decision::Continue);
 balanced_guard::Settling sustained;assert(sustained.update(1,.26,.01,q)==Decision::Hold);
 assert(sustained.update(1.049,.26,.01,q)==Decision::Hold);
 assert(sustained.update(1.051,.26,.01,q)==Decision::Abort);
 assert(std::strstr(sustained.reason(),"50ms"));
 balanced_guard::Settling severe;assert(severe.update(0,.4,.01,q)==Decision::Abort);
 balanced_guard::Settling rotation;assert(rotation.update(0,.1,.15,q)==Decision::Abort);
 balanced_guard::Settling moving;assert(moving.update(0,.20,.01,q)==Decision::Hold);q[11]+=.021;
 assert(moving.update(.01,.20,.01,q)==Decision::Abort);q[11]=0;
 balanced_guard::Settling persistent;assert(persistent.update(0,.19,.01,q)==Decision::Hold);assert(persistent.update(3.01,.19,.01,q)==Decision::Abort);
 balanced_guard::Settling missing;assert(missing.update(0,NAN,.01,q)==Decision::Abort);
 // Losing quiet stability restarts the 200ms recovery window.
 balanced_guard::Settling recovery;assert(recovery.update(0,.26,.01,q)==Decision::Hold);
 assert(recovery.update(.005,.1,.01,q)==Decision::Hold);assert(recovery.update(.15,.19,.01,q)==Decision::Hold);
 assert(recovery.update(.16,.1,.01,q)==Decision::Hold);assert(recovery.update(.361,.1,.01,q)==Decision::Continue);
}
