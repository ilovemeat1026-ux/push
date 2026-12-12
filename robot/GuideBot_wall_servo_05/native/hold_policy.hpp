#pragma once
namespace hold_policy {
inline bool done(double fraction,bool manual_hold,bool requested_exit,bool continuous){
 return (manual_hold&&requested_exit)||(fraction>=1.&&(!manual_hold||!continuous));
}
}
