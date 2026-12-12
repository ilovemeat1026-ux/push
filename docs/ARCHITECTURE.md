# 模块和依赖地图

```mermaid
flowchart TD
    A[auto_wall_press_01/start.sh] --> B[run.py / verified_stance.py]
    C[goal_press_07/start_goal.sh] --> D[preplanned.py / goal_plan.py]
    B --> E[几何与按压规划]
    D --> E
    E --> F[arm_geometry_01 / wall_target_press_01 / wall_target_reach_01]
    B --> G[auto_wall_press_01/base_adjust]
    D --> H[goal_press_07/base_adjust]
    B --> I[wall_target_press_01/target_press_quick_r3]
    D --> J[goal_press_07/arm_residual3/target_press_quick_r3]
    K[RealSense / hand_tracking_05/native] --> L[continuous_01/vision/panel_web.py]
    L --> M[hand_tracking_05/web]
    L --> B
    L --> D
    N[camera_body_calibration_01] --> E
```

## 源码位置

| 部分 | 目录/文件 |
|---|---|
| 当前摄像头服务源码 | `robot/GuideBot_auto_wall_press_continuous_01/vision/` |
| 当前网页 | `robot/GuideBot_hand_tracking_05/web/` |
| RGB-D 采集程序 | `robot/GuideBot_hand_tracking_05/native/{capture_rgbd,stream_rgbd}.cpp` |
| goal07 自带视觉实验代码 | `robot/GuideBot_goal_press_07/vision/`，不能假定与当前服务完全相同 |
| 按钮/手部跟踪 | 相应 `vision` 或 `tools` 中的 `wall_target.py`、`round_button_target.py`、`manual_wall_target.py`、`hand_tracking*.py` |
| 机身外参标定 | `robot/GuideBot_camera_body_calibration_01/` |
| 模型与手部网格 | `robot/GuideBot_arm_geometry_01/`、`robot/GuideBot_elevator_call_01/assets/kinematics/` |
| 共享原生控制头文件 | `robot/GuideBot_arm_preset_01/native/` |
| goal07 手臂控制 | `robot/GuideBot_goal_press_07/arm_residual3/`，与 auto 入口的执行器不是同一文件 |

两个入口分别保留现场快照，不做隐式算法合并。auto 的补偿/路径修改不意味着 goal07 已同步采用；goal07 的停车容差和到位修正也不能套到 auto 上。

## 构建产物对应

| 构建脚本 | 必需产物 |
|---|---|
| `GuideBot_hand_tracking_05/build_camera.sh` | `build/stream_rgbd`、`build/capture_rgbd` |
| `GuideBot_arm_geometry_01/build_read_state_pose.sh` | `build/read_state_pose` |
| `GuideBot_wall_target_press_01/build_quick_r3.sh` | `build/target_press_quick_r3` |
| `GuideBot_auto_wall_press_01/build.sh` | `build/base_adjust` |
| `GuideBot_goal_press_07/arm_residual3/build_quick_r3.sh` | 独立手臂 `build/target_press_quick_r3` |
| `GuideBot_goal_press_07/build.sh` | 独立底盘 `build/base_adjust` |

仓库排除 `build/`，队友须在匹配平台编译；不能拿 x86 二进制替换 ARM64 程序。其余旧入口和测试源码随快照保留，供追溯和复用，非本次推荐启动入口。
