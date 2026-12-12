#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Offline only: no motion SDK imported.
exec /usr/bin/python3 "$ROOT/tools/raise_plan.py" "$@"
