#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export GUIDEBOT_PRESET_REPLAY_MODE=slow
exec bash "$ROOT/replay_arm_preset.sh" "$@"
