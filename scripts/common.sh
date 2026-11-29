#!/usr/bin/env bash
# Source this file from a script; never changes global shell or system packages.
set -euo pipefail
FALCON_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
FALCON_ENV="${FALCON_ENV_PREFIX:-${FALCON_ENV:-$FALCON_ROOT/.venv}}"
FALCON_LOCAL="${FALCON_LOCAL_PREFIX:-$FALCON_ROOT/.local}"
export FALCON_ENV FALCON_ENV_PREFIX="$FALCON_ENV" FALCON_LOCAL_PREFIX="$FALCON_LOCAL"
FALCON_PYTHON="${FALCON_PYTHON:-$FALCON_ENV/bin/python}"
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$FALCON_ROOT"
unset PYTHONHOME
export CYCLONEDDS_HOME="$FALCON_LOCAL/cyclonedds"
export PATH="$FALCON_ENV/bin:$PATH"
