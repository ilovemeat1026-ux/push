#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 "$ROOT/vision/panel_web.py" --host 100.101.36.77 --port 8765 --data-root /home/lxy/.local/state/guidebot/hand_tracking_05/panel_ui
