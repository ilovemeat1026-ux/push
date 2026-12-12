#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="${1:?Usage: bash scripts/start_camera.sh WORKSPACE}"
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 "$WORKSPACE/GuideBot_auto_wall_press_continuous_01/vision/panel_web.py" \
  --host "${GUIDEBOT_BIND_HOST:-0.0.0.0}" --port "${GUIDEBOT_CAMERA_PORT:-8765}" \
  --data-root "${GUIDEBOT_CAMERA_DATA:-$HOME/.local/state/guidebot/hand_tracking_05/panel_ui}"
