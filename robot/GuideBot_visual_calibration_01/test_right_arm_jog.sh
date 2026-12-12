#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -x "$ROOT/build/right_arm_jog" ]]; then
 echo '请先编译独立肩肘组合测试工具。' >&2
 exit 1
fi
if [[ "${1:-}" == --check ]]; then
 exec "$ROOT/build/right_arm_jog" --check
fi
if [[ $# -gt 0 ]]; then echo '仅支持无参数运行，或 --check。' >&2; exit 2; fi
/usr/bin/python3 "$ROOT/tools/check_arm_conflicts.py"
exec /usr/bin/python3 "$ROOT/tools/run_arm_jog.py"
