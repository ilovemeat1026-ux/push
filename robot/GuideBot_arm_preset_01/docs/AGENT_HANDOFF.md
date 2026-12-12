# 当前：上肢预备动作01

用户目标是“到点停稳后自动摆到刚才手入镜的位置，再视觉调整精准按电梯”，嫌流程慢，不要再无关扩展。独立GuideBot_arm_preset_01，不改wall_vision_02/hand_tracking_01。
新增native/arm_preset_plan.hpp记录schema/路径/10轴实测、record/replay两个native、build_arm_preset.sh、tools/run_arm_preset.py、record_arm_preset.sh、replay_arm_preset.sh。
record默认自动70后四DOF调到合适姿态，h输出TRAJECTORY，runner写版本JSON+原子current.json并打印PRESET_SAVED。保留完整走过命令路径/测量终点。h跟随≤.10，旧工具.06不改。replay先验证起始≤.08、schema/所有路径限位/非教学轴不动，段长≤.08、速度≤.04、跟随门槛不变，到位保持（p/r/q）。无视觉微调或按压RPC。本版未实机RUN，current.json尚不存在，不能宣称已自动恢复手入镜。先读README。
真正自动按压还缺局部视觉映射及墙面/电梯任务接线，不能靠把p四轴实测转成目标就声称完成。

最新用户要求回放快一些。新增right_arm_preset_replay_fast.cpp/preset_replay_timing.hpp/build_preset_replay_fast.sh，原入口runner默认选择新独立快版，旧二进制保留，replay_arm_preset_slow.sh选择原版。只改正向速度.04→.07、min单段1.5→.35，.3检查/路径/终点/.10软/.15硬/回收.04/机身保护不改。原runner/checker备份preset_before_fast_replay_20261209_120316。未启动动作。纯时序测试会打印当前记录的名义前后耗时（不含站稳等待），见工具会话5425结果。此改动在arm_preset_01，不改手部跟踪02。
