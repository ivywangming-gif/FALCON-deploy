#!/usr/bin/env bash
# Creates only a project-local conda prefix. Never initializes or contacts DDS.
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
BOOTSTRAP_PYTHON="${BOOTSTRAP_PYTHON:-python3}"
"$BOOTSTRAP_PYTHON" "$FALCON_ROOT/scripts/project_setup.py" bootstrap "$@"
