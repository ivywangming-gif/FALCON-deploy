#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
"${BOOTSTRAP_PYTHON:-python3}" "$FALCON_ROOT/scripts/project_setup.py" fetch "$@"
