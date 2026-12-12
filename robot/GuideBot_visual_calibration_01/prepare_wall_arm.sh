#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --check ]]; then exec "$ROOT/build/right_arm_wall_prepare" --check; fi
if [[ $# -gt 0 ]]; then echo '只支持无参数运行或 --check'; exit 2; fi
/usr/bin/python3 "$ROOT/tools/check_arm_conflicts.py"
exec /usr/bin/python3 "$ROOT/tools/run_wall_arm.py"
