#!/usr/bin/env bash
# SDK tests must run serially in a loopback-only network namespace on Linux.
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
cd "$FALCON_ROOT"
if [[ "${1:-}" == --split-files ]]; then
    shift
    exec "$FALCON_PYTHON" "$FALCON_ROOT/scripts/test_all.py" "$@"
fi
exec "$FALCON_PYTHON" -m pytest "$@"
