#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
/usr/bin/python3 -m py_compile "$ROOT/run.py" "$ROOT/stance.py"
/usr/bin/python3 -m unittest discover -s "$ROOT/tests" -p 'test_*.py' -v
"$ROOT/build/base_adjust" --check
ARM="$ROOT/../GuideBot_wall_target_press_01/build/target_press_quick_r3"
"$ARM" --self-test
if [[ -n "${1:-}" ]]; then
    "$ARM" --verify-plan "$1"
fi
