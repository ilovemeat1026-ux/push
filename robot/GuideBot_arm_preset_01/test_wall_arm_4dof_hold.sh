#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --check ]]; then exec "$ROOT/build/right_arm_wall_4dof" --check; fi
if [[ $# -gt 0 ]]; then echo '只支持无参数或 --check'; exit 2; fi
/usr/bin/python3 "$ROOT/tools/check_arm_conflicts.py"
export GUIDEBOT_WALL_CONTINUOUS_HOLD=1
exec /usr/bin/python3 "$ROOT/tools/run_wall_4dof.py"
