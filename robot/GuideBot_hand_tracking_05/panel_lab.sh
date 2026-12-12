#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -x "$ROOT/build/stream_rgbd" ]]; then
  echo '请先运行 bash build_camera.sh 编译相机工具。' >&2
  exit 1
fi
exec /usr/bin/python3 "$ROOT/tools/panel_web.py" --data-root "$HOME/.local/state/guidebot/hand_tracking_05/panel_ui" "$@"
