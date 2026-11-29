#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
"$FALCON_PYTHON" "$FALCON_ROOT/scripts/check_platform.py"
exec "$FALCON_PYTHON" -m sim2real.minimal self-check "$@"
