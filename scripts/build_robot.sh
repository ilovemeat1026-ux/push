#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="${1:?Usage: bash scripts/build_robot.sh WORKSPACE}"
# Compile only. These build scripts invoke --check, not --probe or a motion session.
bash "$WORKSPACE/GuideBot_hand_tracking_05/build_camera.sh"
bash "$WORKSPACE/GuideBot_arm_geometry_01/build_read_state_pose.sh"
bash "$WORKSPACE/GuideBot_wall_target_press_01/build_quick_r3.sh"
bash "$WORKSPACE/GuideBot_auto_wall_press_01/build.sh"
bash "$WORKSPACE/GuideBot_goal_press_07/arm_residual3/build_quick_r3.sh"
bash "$WORKSPACE/GuideBot_goal_press_07/build.sh"
printf '%s\n' 'Build complete. No camera or robot motion session was started.'
