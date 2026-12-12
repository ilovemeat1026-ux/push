#include "../native/operator_confirmation.hpp"
#include <sstream>
#include <cassert>
int main(){
 using namespace operator_confirmation;
 for(const auto& text:{"RUN\n","\n\nRUN\n"," \t\r\nRUN\r\n","bad\nRUN\n"," RUN \n"}){
  std::istringstream in(text);std::ostringstream out;assert(wait_for_run(in,out)==Result::Run);
 }
 for(const auto& text:{"","\n","wrong\n","run\n"}){
  std::istringstream in(text);std::ostringstream out;assert(wait_for_run(in,out)==Result::EndOfInput);assert(out.str().find("INPUT_CLOSED")!=std::string::npos);
 }
 std::istringstream cancel("\nq\nRUN\n");std::ostringstream out;assert(wait_for_run(cancel,out)==Result::Cancel);
}
