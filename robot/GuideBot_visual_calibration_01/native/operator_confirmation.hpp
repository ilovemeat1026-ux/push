#pragma once
#include <istream>
#include <ostream>
#include <string>
namespace operator_confirmation {
enum class Result {Run, Cancel, EndOfInput};
inline Result wait_for_run(std::istream& input,std::ostream& output){
 std::string answer;
 while(std::getline(input,answer)){
  const auto first=answer.find_first_not_of(" \t\r");
  if(first==std::string::npos){output<<"[WAIT_RUN] 尚未接管；请输入 RUN 并回车，q取消："<<std::flush;continue;}
  const auto last=answer.find_last_not_of(" \t\r");answer=answer.substr(first,last-first+1);
  if(answer=="RUN")return Result::Run;
  if(answer=="q"||answer=="Q"){output<<"[CANCELLED] 操作者取消，未接管。"<<std::endl;return Result::Cancel;}
  output<<"[WAIT_RUN] 输入不是RUN，未启动；请输入 RUN 并回车，q取消："<<std::flush;
 }
 output<<"[INPUT_CLOSED] 控制终端输入已关闭，未接管。请在现场交互终端直接运行。"<<std::endl;
 return Result::EndOfInput;
}
}
