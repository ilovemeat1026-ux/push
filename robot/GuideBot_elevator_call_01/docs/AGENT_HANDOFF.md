# 最新：1.1米工作高度规划与分段试抬

先读WORKING_HEIGHT_PLAN.md。新增官方23/29 DOF URDF离线规划、只读站姿采样、核定路径加载、分段慢抬和反向收回。
实机型号/固定指端TCP/碰撞路径尚未核实。示例四个核定字段全部false；不得由agent改成true或执行RUN。
自动模式与视觉标定现在都要求working_pose_approved.json，缺项在DDS/运动前拒绝。
26项Python离线测试通过；新原生路径校验和局部步长测试通过。未执行高抬手/真实视觉标定/按压。
02/05和原手动小幅测试均未改动。旧段落的观察姿态和3缺项描述为历史，以最新4缺项预检为准。

---

# 最新：自动视觉完整流程测试版

用户指出之前手动调试工具不是目标，要求先写完整闭环再去现场。先读AUTO_VISUAL_ELEVATOR.md。
新入口start_auto_elevator_test.sh：默认只读预检，--simulate success/no-light/tracking-loss/already-on完全离线，
--calibrate实验室测局部视觉Jacobian，--run前置条件齐全且现场人工RUN后才自动运动。
当前真实预检缺实际指端参考、局部视觉映射、真实灭/亮模型。native_servo=true。
缺项时在创建NativeArm前拒绝。用户现在不想去电梯口，不再要求手机照片。

自动协调器tools/servo/core.py，真实RGB-D感知perception.py、原生IPC适配arm.py、标定calibrate.py。
新right_arm_servo.cpp是独立二进制，手动RUN后抬到已测观察姿态并服务UNIX IPC，未由agent运行。
图像fresh+递增帧号、有限三轴小步、局部标定范围、接触角度/时间/估计力矩、心跳和原保护。
相机point3D+面板法向求误差，经实测局部3×3视觉映射，不假设未知手眼外参或高度角度表。

相机新增/hand指端准备页，冻结点实际接触点并确认后保存；指端必须完整进入画面。
相机服务已在无动作进程时正常重启，PID113908（随重启改变），只重启此项目的摄像头进程。
原面板参考/数据保留。手指不可动，中指仅候选，不得假称已找到/标定真实接触点。
23项Python及原生保护/IPC/步长策略离线测试通过，无真实标定/自动试按。
已实现软件主链，不代表机器人已完成自动按键；仍需准备数据和现场验收。

---

# 最新：统一电梯测试工作台（2026-12-08）

用户现在不想去电梯旁，要求先写好完整测试工具再去调整。先读ELEVATOR_TEST_WORKBENCH.md。
入口start_elevator_test.sh：菜单1人工RUN抬手微调/姿态记录/短轨迹试按，2高度/预备记录，
3/4现场灭/亮采样，5阈值校准，6看灯状态，7只读检查。默认lab，--scene competition分开。
用户目标按钮约1.1米，仅记录；height_to_joint_mapping未标定，不是自动升到该高度。

right_arm_jog新增h/t/g/ARM_PRESS/a：先记录hover/contact（肩/肘每轴最多.015rad，其余轴不变），
g回hover、人工ARM_PRESS确认后a才单次2s进/.2s停/2s退；未记录/未确认/实测偏差会拒绝。
额外肩肘估计力矩变化>1Nm退出，不是标定末端力控。h/t为本会话内使用，不自动跨站位重放。
n/m肩精调、f/v肘精调，每次.005rad；原u/d/b/s/i/o/r/q保留；READY前清除提前输入。
包装器保存姿态JSON/相机/console.log，试按时只读启动lamp_cli watch，当前scene由环境传递。

lamp_state.py/lamp_cli.py：针对已标注固定面板，排除灯内部特征，用周围特征定位并统计橙色。
真实未亮图片自匹配通过，但真实亮灯样本还没有；不伪造校准模型。需各>=3真实标注样本，
不分离拒绝，三帧亮灯、区分already_on和off_to_on_confirmed；不等于证明本次按成功。
visual_reference.py抽取locate_panel，原match_panel默认行为保留；相机服务未重启。

9项Python测试及独立C++短轨迹/门禁离线测试通过，native编译和--check通过；尚无实际试按。
仅部署软件、离线检查；agent未RUN、未发布运动，未动02/05或共享SDK/动作/导航。

---

# 2026-12-08 电梯面板标注界面

最新141836用户u/b各一步成功并正常释放，机器人图中手仍在左边缘，指端不全。
同一test_right_arm_jog.sh新增i/o肩roll索引23每次+/-0.02rad，相对启动[-.04,+.08]rad。
先让用户i一次、观察是否往画面内，不自动反复移动；并新增JOG-MEASURE实测输出。
正常收回先恢复roll再肘再肩。拒绝目标先验证再入队，避免拒绝后仍改下一目标。
编译/--check通过，无agent RUN；旧binary备份right_arm_jog_before_side_20261208。
仍为空载人工关节微调，不是视觉伺服或按压。

最新：141001微调在接管时左踝index5速度.191244越.18停，gyro.0181/tilt.00682/状态时效正常。
仅独立right_arm_jog增加接管有界待稳：.18~.25冻结权重/轨迹，低于.18持续.2s恢复，
单次3s/累计5s超时或>=.25失败；其他保护及接管后腿速.18立即退出均不变。
独立acquire_settle.hpp，原02/05没有改动；离线回归/编译通过，agent未RUN。
用户仍运行test_right_arm_jog.sh，注意HOLD/RESUME。详见RIGHT_ARM_TEST.md最后一节。

微调首次在接管阶段被base is moving or tilted保护停下；尚未进入肩肘轨迹，已释放。
旧日志缺少瞬时数值，不能判定具体原因。现仅增加原生--diagnose和STOP具体指标打印，阈值/运动不变。
事后被动5秒5251条，腿速峰值.0949、gyro .0234、倾角.0062，全部正常；不等于原触发根因确定。
已编译/--check，不由agentRUN；用户可原地稳住后人工重试同test_right_arm_jog.sh。

最新第五步：用户不想外部拍照，希望保持后微调。test_right_arm_jog.sh已部署，
人工RUN到第二档后保持最多60秒。u/d调肩、b/s调肘，每次0.03rad/1秒；r正常收回，q取消释放。
明确只是人工关节微调，不是视觉伺服或按压。详见RIGHT_ARM_TEST.md第五步。
范围肩相对初始[-.70,0]，肘[0,.50]，左臂保持，未知轴不控。
run_arm_jog.py自动保存保持期相机帧和日志，不再要求用户拍手机照片。
native/jog_logic.hpp有固定范围/非法命令检查，--check在DDS前退出；真实运行必须TTY。
编译和离线检查通过，agent未RUN。第二档已用户实测成功但手指端仍在画面外。

最新第四步：test_right_reach02.sh人工RUN，肩-0.55rad/肘+0.40rad，6s/5s/停5s/肘回5s/肩回6s。
约30秒，独立第二档，原首档及单关节工具不变。--check和无RUN EOF入口测试通过。
用户手指不能动，中指仅候选接触点，尚未验证几何/TCP；需看完整指端，绝不接触按钮。
当前未由agent启动任何机械臂测试。

最新：用户要求继续，第三步test_right_reach.sh已部署并编译/--check通过。
人工RUN后分阶段肩-0.30rad/肘+0.25rad/停5秒/肘回/肩回/释放，共约22秒。
日志和相机抓图保存在~/.local/state/guidebot/elevator/arm_tests/，见RIGHT_ARM_TEST.md第三步。
仅做离线检查和无RUN的EOF退出测试，未由agent执行实机组合动作。
相机服务检查ready=true，9.4fps。等待用户输出与照片再判定姿态/视野。

右肘已有用户实测成功：目标4.58度、实测4.91度、返回残差0.94度、正常释放。
下一入口test_right_shoulder.sh已准备，人工RUN后仅索引22肩pitch减0.15rad约8.6度，
3秒运动/3秒停/3秒回，非完整前伸。见RIGHT_ARM_TEST.md第二步。agent仅--check，未RUN。

12月8日后续：用户已切至走跑模式并说明右臂周围无人，准备独立右肘小幅测试。
先读RIGHT_ARM_TEST.md。native/right_elbow_test.cpp、test_right_arm.sh、build_arm_test.sh、
tools/check_arm_conflicts.py及复制的controller_lock.hpp已部署；--check不初始化DDS。
未执行RUN、未发布动作。下一步由用户现场启动约4.6度右肘测试，非完整抬手/按压。
相机程序和02/05都没有接入该测试；不得自动代替用户启动。

独立项目：/home/lxy/GuideBot_elevator_call_01。02/05和共享导航/动作资源均未修改。
新增 panel_lab.sh、tools/panel_web.py、web/index.html、native/stream_rgbd.cpp，build_camera.sh新增stream编译。
服务端口8765，私有Tailscale地址；启动即读相机，不控底盘和上肢。
当前后台服务启动PID56460（后续重启可能改变），日志 /tmp/guidebot_panel_ui.log。
旧预览PID19808已不存在，本次没有停止别人的相机或机器人进程。

浏览器流程：实时RGB-D → 冻结保存同帧彩色和对齐深度 → 框面板 → 点UP中心 → 保存 → 连续匹配。
数据 ~/.local/state/guidebot/elevator/panel_ui/{captures,references}，scene区分lab/competition。
只恢复本服务目录内且图像SHA匹配的参考。不接受用户任意路径。
算法沿用ORB/RANSAC，不是任意箭头语义识别；没有手臂控制、视觉伺服、亮灯验证、自动按键。
机器人系统Python6项测试全部通过；本地HTTP测试因沙箱socket权限失败，已在机器人正常环境验证。
Node语法检查通过；未运行真实浏览器自动化。真实相机RGB-D服务已出帧，约10fps。
实采链路检查ID 20261208_113117_319914_ce144749，仍是实验室画面；未创建不实电梯参考。
UI匹配更新间隔500ms加实际算法耗时，与采集帧率不同。保存失败时保留冻结图让用户修标注。

下一步：用户遥控到实验室电梯，停稳后浏览器冻结标注；评估反光/特征/深度，验证实际红圈位置。
勿将像素误差直接接机器人控制。示教仍需独立动作资产和人工现场启动。

## 墙面方块独立实验（2026-12-08晚）

用户暂不用高抬手脚本，先在实验室轻触1.1–1.2米高、约5cm灰色胶带方块。
新增 /wall 和 /api/wall，只读识别、距离检查及用户确认后保存，tools/wall_target.py；不接自动手臂。
独立数据 panel_ui 同级 wall_target，不覆盖电梯 references/latest。最近冻结图可从磁盘恢复。
真实采集20261208_211717_468739_11038d85检测到方块中心[360.75,146]、深度.386m；未触碰、未抬手。
灰带在实际画面偏蓝，使用四边轮廓，不依赖固定颜色。唯一候选或用户点中轮廓才接受；多候选拒绝。
实时检查是静止取景诊断，不具备目标身份长期跟踪/接触判断，不可用于直接驱动机械臂。
新增真实图/空白/多目标/种子点消歧检查通过。用户下一步在 /wall 确认轮廓后保存，再连续检查。

### 墙面识别稳定与推送更新

用户反馈轮询提速后抖动、帧率不足。新增wall_tracking.py：矩形边长/夹角/填充率、重复轮廓去重，保存目标的Lab外观和位置/面积关联，连续3个不同sequence才stable，中心恒速Kalman平滑。丢失帧detected=false且无预测中心；大创新重置避免明显拖尾。不用于驱动手臂。
/wall/stream逐新采集帧推送MJPEG，/api/wall/status轻量状态。每个采集帧只处理一次，参考图缓存，OpenCV限2线程避免与RGB-D对齐争抢。仍640×480、原RGB-D15请求，实际9.8fps，没有降低分辨率或宣称30fps。
30项测试通过（新增几何/静态抖动/重复帧不加置信/遮挡失效/跳目标拒绝）。实际推送同时10次状态抽查均stable，序号每.4秒增加4，相机9.8fps；记录evidence/wall_tracking/live_check.json。未做大范围运动/复杂遮挡场景验收。
相机服务PID294059，随重启改变。用户刷新/wall后开始实时检查；已保存目标保留，未启动手臂。
