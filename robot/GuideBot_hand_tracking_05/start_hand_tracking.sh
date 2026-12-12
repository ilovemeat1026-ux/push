#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
echo '手部跟踪05：独立相机预览，不控制机械臂。'
exec bash "$ROOT/panel_lab.sh" "$@"
