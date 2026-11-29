#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
exec "$FALCON_PYTHON" -m sim2real.minimal "$@"
