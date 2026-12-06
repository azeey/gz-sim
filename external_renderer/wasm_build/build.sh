#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
export PATH="/opt/homebrew/bin:$HOME/.local/bin:$PATH"

# Locate Emscripten SDK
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

# Locate cmake (prefer pixi env cmake if system cmake missing)
if command -v cmake >/dev/null 2>&1; then
  CMAKE_BIN="$(command -v cmake)"
elif [ -x "${WS_ROOT}/.pixi/envs/default/bin/cmake" ]; then
  CMAKE_BIN="${WS_ROOT}/.pixi/envs/default/bin/cmake"
else
  echo "Error: cmake not found." >&2
  exit 1
fi

MUJOCO_SRC="${WS_ROOT}/build/gz-physics/third_party/mujoco_vendor/mujoco_ext-prefix/src/mujoco_ext"
MUJOCO_DEPS="${WS_ROOT}/build/gz-physics/third_party/mujoco_vendor/mujoco_ext-prefix/src/mujoco_ext-build/_deps"
MUJOCO_BUILD="${SCRIPT_DIR}/build/mujoco"
GZ_BUILD="${SCRIPT_DIR}/build/gz"

# Step 1: Build MuJoCo 3.11.0 static Wasm libraries (if not already built)
if [ ! -f "${MUJOCO_BUILD}/lib/libmujoco.a" ]; then
  echo "[wasm_build] Building MuJoCo 3.11.0 static Emscripten libraries..."
  emcmake "${CMAKE_BIN}" -S "${MUJOCO_SRC}" -B "${MUJOCO_BUILD}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_SHARED_LIBS=OFF \
    -DMUJOCO_BUILD_EXAMPLES=OFF \
    -DMUJOCO_BUILD_TESTS=OFF \
    -DMUJOCO_BUILD_SIMULATE=OFF \
    -DMUJOCO_BUILD_STUDIO=OFF \
    -DMUJOCO_BUILD_TESTS_WASM=OFF \
    -DMUJOCO_TEST_PYTHON_UTIL=OFF \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
    -DFETCHCONTENT_SOURCE_DIR_LODEPNG="${MUJOCO_DEPS}/lodepng-src" \
    -DFETCHCONTENT_SOURCE_DIR_MARCHINGCUBECPP="${MUJOCO_DEPS}/marchingcubecpp-src" \
    -DFETCHCONTENT_SOURCE_DIR_QHULL="${MUJOCO_DEPS}/qhull-src" \
    -DFETCHCONTENT_SOURCE_DIR_TINYXML2="${MUJOCO_DEPS}/tinyxml2-src" \
    -DFETCHCONTENT_SOURCE_DIR_TINYOBJLOADER="${MUJOCO_DEPS}/tinyobjloader-src" \
    -DFETCHCONTENT_SOURCE_DIR_CCD="${MUJOCO_DEPS}/ccd-src" \
    -DFETCHCONTENT_SOURCE_DIR_MINIZ="${MUJOCO_DEPS}/miniz-src" \
    -DCMAKE_CXX_FLAGS="-fexceptions" \
    -DCMAKE_C_FLAGS="-O2"
  "${CMAKE_BIN}" --build "${MUJOCO_BUILD}" --target mujoco -j8
fi

# Step 2: Configure & build Gazebo static libs + gz_sim_worker.{js,wasm}
echo "[wasm_build] Building gz_sim_worker.{js,wasm}..."
emcmake "${CMAKE_BIN}" -S "${SCRIPT_DIR}" -B "${GZ_BUILD}" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release
"${CMAKE_BIN}" --build "${GZ_BUILD}" --target gz_sim_worker -j8

ls -lh "${SCRIPT_DIR}/dist/gz_sim_worker.js" "${SCRIPT_DIR}/dist/gz_sim_worker.wasm"
echo "[wasm_build] Build complete!"
