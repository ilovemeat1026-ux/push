# 自动视觉电梯测试版：2026-12-08

用户要求的是完整视觉闭环，而不是不断手输关节指令。本轮新增独立协调器、真实RGB-D感知、
局部视觉—关节标定及原生执行器，不改02/05。没有由agent启动机械臂或试压。

## 自动流程

前置条件与实际目标检查 → 操作员RUN → 沿已核定路径抬到工作姿态 → 定位指端和按钮 →
用RGB-D中的三维误差微调 → 稳定对准 → 受限短行程按压 → 第一个亮灯观测即停止前推 →
多帧确认 → 退回预备点并收手。

灯不亮到行程/时间上限也退回；图像过期、目标/指端丢失、运动越界、原生保护或心跳失败则停止。
初始已经亮灯不重复按；不会把“已经亮”报告为机器人刚按成功。

## 入口

只读预检（默认，不创建运动会话）：

```bash
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh
```

完全离线模拟（不调用SDK）：

```bash
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --simulate success
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --simulate no-light
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --simulate tracking-loss
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --simulate already-on
```

实验室视觉标定（空旷处，仍需原生终端人工RUN）：

```bash
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --calibrate
```

前置条件全部满足后才允许现场自动测试，仍要求人工RUN：

```bash
bash /home/lxy/GuideBot_elevator_call_01/start_auto_elevator_test.sh --run
```

正式场地另外加`--scene competition`，只使用该场地的面板和亮灯模型。
此版本不控制底盘，不负责走到电梯口，也不是已验收的比赛版本。

工作高度规划与分段试抬见[工作姿态说明](WORKING_HEIGHT_PLAN.md)。先验证工作姿态，再采指端参考和局部映射。

## 当前真实缺项

部署时预检：native_servo=true；hand_reference=false、visual_mapping=false、working_pose_plan=false、lamp_model=false。
因此现在运行--run会在创建运动会话前拒绝，不会猜测关节角去按。

1. 指端参考：机器人原有画面中指端仍未完整可见，必须先让真正接触点完整进入画面。
   浏览器`http://100.101.36.77:8765/hand`冻结后点实际固定指端，确认后保存；不需手机照片/人工贴标。
   一次准备不是比赛运行时人工辅助。不能用手腕或指端以外的纹理点代替TCP。
2. 局部视觉映射：--calibrate在已测观察姿态对肩pitch/roll/肘各做+0.01rad并返回，
   记录实测关节变化与指端RGB-D变化，检查重复性、条件数和非退化后才保存局部3×3映射。
   每次校准均为人工启动；不是自动猜测手眼外参。相机安装位置改变后必须重新准备/校准。
3. 真实灯样本：当前只有灭灯参考，没有真实橙灯亮起样本。通过start_elevator_test.sh菜单3/4/5采集与校准。
   未采到现场数据，不生成伪模型或声称亮灯准确率已验证。

1.1米是用户提供的按钮离地估计，本程序靠实际相机中的按钮/指端位置工作，没有把1.1米伪装成已知关节目标。
如果当前机械臂可达范围或相机视野不满足要求，将退出并要求调整，不会无限扩展运动范围。

## 控制与限制

- 局部视觉映射将相机坐标中的三维偏差换算成肩pitch/roll/肘小步；不是直接把像素当角度。
- 原生执行器right_arm_servo独立构建，IPC是本用户0600的UNIX datagram；每个请求有session和request_id。
- 图像时效<=0.5秒且帧号递增；普通单次关节变化<=0.005rad，标定模式<=0.01rad；每步1秒。
- 自动模式要求已核定的分段工作姿态路径；三轴视觉微调限制在工作中心±.08rad内。旧手动第二档工具保留原限制。
- 超过标定中心±.08rad的局部区域拒绝继续使用旧映射；不会假定映射全空间有效。
- 微调对准稳定3帧；第一次检测到橙灯亮即hold，不等三帧后还继续前推；3帧确认后退回。
- 按压每次预测指端位移0.5mm，累计预测位移最多6mm、按压最多8秒；原生接触模式每轴总角度变化<=.015rad。
  这些是预测位移与关节限幅，不是已验证的毫米级接触精度。
- 接触阶段估计关节力矩变化>1Nm退出；不是标定的末端力控。真实按钮行程、力和深度精度仍需现场验证。
- 客户端心跳失联2秒原生停止并释放；所有低层状态/机身/跟随/调度保护仍生效。
- 正常或有可用原生路径时先回预备再收手；原生硬保护/急停时不继续轨迹，只释放。软件不能代替硬件急停。

## 已验证与未验证

26项Python测试通过：完整模拟闭环、灯不亮退出、已亮不按、首亮即停、遮挡/过期处理、
无标定不创建执行器、三维反投影/面板法向、原有相机与亮灯回归等。
原生执行器编译/--check、IPC权限/关联/重复端点/格式错误，以及步长/时效/帧序/接触包络的离线测试通过。
没有发布真实自动视觉运动命令，没有执行标定动作，没有现场按键效果或控制精度验收。

用户现在可留在实验室做指端可见性和一次性标定准备，补齐后才去电梯旁采亮灯样本和试完整流程。
