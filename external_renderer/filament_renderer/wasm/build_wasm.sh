#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FIL_REN_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${FIL_REN_DIR}/../../../.." && pwd)"
export PATH="/opt/homebrew/bin:$HOME/.local/bin:$PATH"

if ! command -v emcc >/dev/null 2>&1; then
  if [ -f "${WS_ROOT}/scratch/emsdk/emsdk_env.sh" ]; then
    export EMSDK_QUIET=1
    # shellcheck disable=SC1091
    source "${WS_ROOT}/scratch/emsdk/emsdk_env.sh"
  else
    echo "Error: emcc not found in PATH or ${WS_ROOT}/scratch/emsdk" >&2
    exit 1
  fi
fi

if [ -x "${WS_ROOT}/.pixi/envs/default/bin/cmake" ]; then
  CMAKE_BIN="${WS_ROOT}/.pixi/envs/default/bin/cmake"
elif command -v cmake >/dev/null 2>&1; then
  CMAKE_BIN="$(command -v cmake)"
else
  echo "Error: cmake not found." >&2
  exit 1
fi

if [ -x "${WS_ROOT}/.pixi/envs/default/bin/ninja" ]; then
  NINJA_BIN="${WS_ROOT}/.pixi/envs/default/bin/ninja"
else
  NINJA_BIN="$(command -v ninja)"
fi

BUILD_DIR="${FIL_REN_DIR}/wasm_build"
DIST_DIR="${FIL_REN_DIR}/wasm_dist"
mkdir -p "${BUILD_DIR}" "${DIST_DIR}"

emcmake "${CMAKE_BIN}" -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" -G Ninja \
  -DCMAKE_MAKE_PROGRAM="${NINJA_BIN}" \
  -DCMAKE_BUILD_TYPE=Release

"${CMAKE_BIN}" --build "${BUILD_DIR}" --target gz_filament_renderer -j8

# Assemble clean 2-file ES module bundle (gz_filament_renderer.js + .wasm)
# supporting BOTH `await mod.default({ canvas, locateFile })` AND named exports!
cp -f "${BUILD_DIR}/gz_filament_renderer.wasm" "${DIST_DIR}/gz_filament_renderer.wasm"

python3 - "${BUILD_DIR}/gz_filament_renderer.js" "${SCRIPT_DIR}/esm_wrapper.js" "${DIST_DIR}/gz_filament_renderer.js" <<'PY'
import sys
core_path, wrap_path, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
with open(core_path, 'r', encoding='utf-8') as f:
    core = f.read()
with open(wrap_path, 'r', encoding='utf-8') as f:
    wrap = f.read()

marker = 'export default createFilamentCore;'
if marker not in core:
    raise SystemExit(f"Expected '{marker}' in Emscripten output {core_path}")
merged = core.replace(marker, '') + '\n' + wrap
with open(out_path, 'w', encoding='utf-8') as f:
    f.write(merged)
PY

ls -lh "${DIST_DIR}/gz_filament_renderer.js" "${DIST_DIR}/gz_filament_renderer.wasm"
echo "[filament_wasm] Build complete!"
