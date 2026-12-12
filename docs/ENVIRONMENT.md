# 构建环境

源码来自 ARM64 Ubuntu 20.04 / NVIDIA Jetson 机器人。SDK、系统相机库、编译产物和真实运行状态目录没有打包进 Git。

## 机器人系统依赖

可使用 Ubuntu 包 `build-essential cmake libeigen3-dev nlohmann-json3-dev python3-numpy python3-scipy python3-opencv`。系统级安装和机器人驱动应由设备维护者统一管理，本仓库不会自动 apt 安装或重启服务。

Unitree SDK2 上游：https://github.com/unitreerobotics/unitree_sdk2 。现场目录为 `/opt/unitree_robotics/unitree_sdk2`，原构建使用 `lib/aarch64` 和 `thirdparty/lib/aarch64` 的库；需按上游说明部署与设备匹配的 SDK。快照采集时该目录没有可读取的 `.git/HEAD`，不能给它冒充一个准确的上游 commit。文件指纹如已收集则记录在 `runtime_environment.json`。

Intel librealsense 上游：https://github.com/IntelRealSense/librealsense 。现场构建默认使用 `/usr/local/include/librealsense2/rs.hpp`、`/usr/local/lib/librealsense2.so`。Jetson 的内核与 USB 支持需匹配设备，不能假设桌面 pip 安装能替代驱动和 C++ SDK。

核心 Python 依赖是 NumPy、SciPy、OpenCV。原系统 dpkg 记录为 NumPy `1:1.17.4-5ubuntu3.1`、SciPy `1.3.3-3build1`、OpenCV `4.2.0+dfsg-5`；这些是包管理器版本，不保证等于 Python 当前搜索路径实际导入的版本。

## 不同用户名/路径

`scripts/prepare_workspace.py` 只在新副本中替换原机路径、相机地址、SDK 路径，保留 `robot/` 原始哈希。推荐让相机和控制器在同一机器人上运行，`--camera-host 127.0.0.1`。浏览器从电脑访问机器人实际地址的 8765 端口。

原生构建脚本仍针对 ARM64。开发电脑执行静态检查和编辑不要求连接机器人；两个入口的 `--check`/`--probe` 与静态检查不同，前者需要真实摄像头、标定和 DDS 状态。仅 `--check` 不发运动指令，去掉它可能进入现场 RUN 流程。

## 标定和目标状态

标定快照只用于原机器人、原相机安装的复现和分析，不作为新设备默认标定。新的相机安装需重新采集外参。按钮模板、冻结图、手部参考、会话日志需要现场重新生成；初始化工具不会捏造这些数据，也不会从旧路径自动加载已失效的参考照片。
