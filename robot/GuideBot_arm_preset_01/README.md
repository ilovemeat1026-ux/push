# 上肢预备动作01

独立于wall_vision_02和hand_tracking_01；不改原控制器文件，不运行导航。

一次记录：bash /home/lxy/GuideBot_arm_preset_01/record_arm_preset.sh 。现场RUN后，预备到70度，再在空载空间按已验证顺序c20、e60、e30、e10、c5（每条等STEP_DONE），红十字/指端姿态合适后h。必须看到[PRESET_SAVED]和文件路径才算保存完成。然后r收回。

以后回放：bash /home/lxy/GuideBot_arm_preset_01/replay_arm_preset.sh 。默认读取 ~/.local/state/guidebot/arm_preset_01/presets/current.json 。文件含完整已走命令路径和10轴实测终点，不使用旧p打印的四轴值伪造路径。RUN后起始姿态各轴需与记录匹配≤.08rad；加载时先校验schema、轴顺序、全路径限位和非教学轴不变，按≤.08rad小段、≤.04rad/s回放，段间校验跟随。到位持续保持，r按路径收回，q/Ctrl+C或硬保护停止释放。

原.10软/.15硬跟随、状态时效、PR、机身角速.15、腿有界暂停等不放宽。记录h要求≤.10跟随，与正常继续调整的软门槛一致；同时保存命令与实测，不能把实测误差误当成已消除。旧工具h的.06限制不改。

真正保存的位置仍需操作者现场录一次h；当前无current.json，不会自动假定已录好。记录/回放工具已编译和离线验证，未启动实机动作。不要在充电连接或路径有障碍时使用。控制脚本不可并行。

预备动作只解决“先摆到位”。尚未接自动视觉微调/墙面触碰/电梯灯确认，也未完成视觉—关节Jacobian；回放终点不是自动按压成功。比赛集成时应让导览到点后调用同一预备路径及视觉控制器，不应并行启动多个arm_sdk发布器。未来由上层明确确认停稳、接管再执行；本工具当前只接受现场RUN。

## 加速回放02

原replay_arm_preset.sh现默认选择独立right_arm_preset_replay_fast：上限.07rad/s，单段最短.35秒；同一条记录路径、原.08rad分段、段后.3秒跟随检查不变。原.10/.15跟随/机身/状态保护、kp/kd、回收速度均不改；没有改变终点或录制数据。
旧速二进制right_arm_preset_replay保留，replay_arm_preset_slow.sh可用原.04rad/s/最短1.5秒回放。录制程序不受影响。快版仅编译/离线验证，尚未实机RUN；负载下跟随/平衡等待仍可能延长或终止动作，不保证到位时间。
