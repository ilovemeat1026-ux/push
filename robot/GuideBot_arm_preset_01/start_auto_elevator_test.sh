#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Preflight/simulation are read-only. Real run/calibration still needs the native operator RUN.
exec /usr/bin/python3 "$ROOT/tools/auto_elevator.py" "$@"
