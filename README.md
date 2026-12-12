# GuideBot 电梯按压协作开发

这是 2026-12-12 从机器人 `/home/lxy` 导出的源码快照，集中保存两个正在开发的入口及相机、网页、运动学和手臂执行依赖。原始实现保存在 `robot/`，不把两个实验版本合并成同一套控制逻辑。

| 入口 | 当前用途 | 说明 |
|---|---|---|
| `GuideBot_auto_wall_press_01/start.sh --turn-speed 0.35` | 完整站位规划、局部里程计接近、手臂按压 | 快照包含 `v7_contact_path`；实际版本以启动输出为准 |
| `GuideBot_goal_press_07/start_goal.sh --check` | 只读测量及固定目标规划 | `--check` 不移动，但需要连接机器人状态和相机；去掉参数才进入现场 RUN 流程 |

**当前没有完成真实电梯全流程验收。** 离线路径通过不代表实物接触或按钮触发成功。原装橡胶手、约 24.9 mm 接触补偿及各版本力矩阈值见对应源码。两个主入口的按压仍要求现场输入 `PRESS`。局部里程计目标跟踪不等于 SLAM 建图或自动避障。

## 新队友开始使用

```bash
git clone https://github.com/ilovemeat1026-ux/push.git
cd push
python3 scripts/validate_snapshot.py
python3 -m unittest discover -s tests -v
```

代码保留了机器人上的原始路径。请生成一个独立工作副本，工具不会覆盖已有目录，也不会启动服务或动作：

```bash
python3 scripts/prepare_workspace.py --dest "$HOME/guidebot_elevator_ws" --camera-host 127.0.0.1 --dry-run
python3 scripts/prepare_workspace.py --dest "$HOME/guidebot_elevator_ws" --camera-host 127.0.0.1
```

此步骤适配 `/home/lxy`、`Path.home()/GuideBot_*`、相机主机地址和 SDK 路径。JSON 标定和模型数据不做字符串替换，以保留校验值。后续编辑原始 `robot/` 源码后，请生成新的工作副本；副本不会自动同步。

## 机器人端依赖与编译

目标环境为 ARM64 Ubuntu 20.04 / Unitree G1。开发电脑可以编辑、静态检查和运行独立单元测试；以下原生构建使用 ARM64 Unitree 库，应在目标机器人或匹配工具链上完成。

- Python 3、NumPy、SciPy、OpenCV；Jetson 建议使用现有 apt 安装，其他开发环境可参考 `requirements.txt`。
- `g++`、`cmake`、`libeigen3-dev`、`nlohmann-json3-dev`。
- Unitree SDK2：`/opt/unitree_robotics/unitree_sdk2`，包含 `include/`、`thirdparty/`、`lib/aarch64/`；SDK 和库不随本仓库复制，详见 [环境说明](docs/ENVIRONMENT.md)。
- Intel librealsense2 头文件和共享库，现有构建默认使用 `/usr/local/include`、`/usr/local/lib`。

```bash
bash scripts/build_robot.sh "$HOME/guidebot_elevator_ws"
```

只编译两条入口实际需要的相机、状态读取器、底盘与手臂执行器，原生 `--check` 不创建运动会话。

## 相机、标定与运行

```bash
bash scripts/start_camera.sh "$HOME/guidebot_elevator_ws"
```

浏览器页面：`http://机器人地址:8765/wall`、`http://机器人地址:8765/hand-track`。默认监听 `0.0.0.0:8765`；协调器默认访问机器人本机 `127.0.0.1:8765`。只启动一套相机服务，避免重复占用 RealSense。也可通过 SSH 转发 8765 端口访问。

标定在 `~/.local/state/guidebot/camera_body_calibration_01/current.json`。仓库带有原机器人的 [标定快照](config/robot/calibration_snapshot.json)，**其他机器人或相机安装发生变化时，应重新标定**。仅恢复原机器人且相机安装不变时，可显式执行下列命令；它拒绝覆盖现有标定：

```bash
python3 scripts/restore_calibration.py --original-robot-same-camera-mount
```

重新标定入口是 `GuideBot_camera_body_calibration_01/start_calibration.sh`；其 `--check` 为只读预检，实际采集需要现场 RUN 和手臂活动空间。目标参考图、按钮选择、相机数据和会话日志存储在用户状态目录，本仓库不携带旧目标的冻结照片；启动后需在网页重新选择目标。

在工作副本运行：

```bash
bash "$HOME/guidebot_elevator_ws/GuideBot_goal_press_07/start_goal.sh" --check
bash "$HOME/guidebot_elevator_ws/GuideBot_auto_wall_press_01/start.sh" --turn-speed 0.35
```

原机器人上用户已有的两个命令仍保留，上传操作不会修改或重启它们。编译/检查通过后，真实动作由现场操作员启动；不要同时运行两个上肢控制入口。

## 协作与已知问题

- 分支建议：视觉与网页、站位规划、手臂接触规划分别开发，通过 PR 说明验证场景和日志。
- [模块和依赖地图](docs/ARCHITECTURE.md)：入口调用链、相机模块位置、构建对应关系。
- [已知问题与验证边界](docs/KNOWN_ISSUES.md)：包括网页“选取按键”后图片消失，以及按压规划和真实接触差异。
- [原始快照清单](docs/source_snapshot.json)：文件 SHA-256、导出时间和排除项。`robot/` 的历史 README/AGENTS 保留用于追溯，旧版本文档不能作为当前物理验收证明。
- [第三方资源说明](THIRD_PARTY_NOTICES.md)。没有复制账号、SSH 密钥、GitHub 凭据、历史现场照片或编译产物。
