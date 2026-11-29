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
# After the native build, use the same pinned official DDS binary for Python
# diagnostics and C++. The source-built prefix is only needed to bootstrap the
# Python package before the native SDK is installed; no DDS runs in bootstrap.
if [[ "$(uname -s)" == Linux && -x "$FALCON_PYTHON" ]]; then
    FALCON_SDK_SITE="$("$FALCON_PYTHON" -c 'import sysconfig; print(sysconfig.get_path("platlib"))')"
    if [[ -f "$FALCON_SDK_SITE/.falcon_sdk2_libs/libddsc.so" ]]; then
        mkdir -p "$FALCON_LOCAL/sdk2-dds"
        FALCON_DDS_LINK="$FALCON_LOCAL/sdk2-dds/lib"
        if [[ -L "$FALCON_DDS_LINK" ]]; then
            if [[ "$(readlink -f "$FALCON_DDS_LINK")" != "$(readlink -f "$FALCON_SDK_SITE/.falcon_sdk2_libs")" ]]; then
                echo 'SDK DDS runtime points to a different environment' >&2
                return 2
            fi
        elif [[ -e "$FALCON_DDS_LINK" ]]; then
            echo 'SDK DDS runtime must be the installed SDK library symlink' >&2
            return 2
        else
            ln -s "$FALCON_SDK_SITE/.falcon_sdk2_libs" "$FALCON_DDS_LINK"
        fi
        export CYCLONEDDS_HOME="$FALCON_LOCAL/sdk2-dds"
    fi
fi
export PATH="$FALCON_ENV/bin:$PATH"
