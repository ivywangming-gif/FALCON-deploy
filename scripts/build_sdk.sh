#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/common.sh"
if [[ "$(uname -s)" != Linux ]]; then
    echo 'The official Unitree SDK2 native backend requires Linux; use Python SDK on macOS.' >&2
    exit 2
fi
"$FALCON_PYTHON" "$FALCON_ROOT/scripts/project_setup.py" fetch --only unitree_sdk2
cmake -S "$FALCON_ROOT/native/cpp_sdk_binding" -B "${FALCON_NATIVE_BUILD:-$FALCON_ROOT/build/native-$(uname -m)}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DUNITREE_SDK2_ROOT="$FALCON_ROOT/third_party/unitree_sdk2" \
  -DPython_EXECUTABLE="$FALCON_PYTHON" \
  -DFALCON_PYTHON_SITE="$("$FALCON_PYTHON" -c 'import sysconfig;print(sysconfig.get_path("platlib"))')" \
  -Dpybind11_DIR="$("$FALCON_PYTHON" -m pybind11 --cmakedir)" \
  -DCMAKE_INSTALL_PREFIX="$FALCON_ENV" "$@"
cmake --build "${FALCON_NATIVE_BUILD:-$FALCON_ROOT/build/native-$(uname -m)}" --parallel "${FALCON_BUILD_JOBS:-2}"
cmake --install "${FALCON_NATIVE_BUILD:-$FALCON_ROOT/build/native-$(uname -m)}"
"$FALCON_PYTHON" "$FALCON_ROOT/scripts/check_platform.py" --require-native
