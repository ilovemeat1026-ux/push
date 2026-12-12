#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
/usr/bin/python3 "$ROOT/tools/check_arm_conflicts.py"
exec /usr/bin/python3 "$ROOT/tools/run_arm_preset_quick03.py"  --replay "$@"
