#!/usr/bin/env bash
# Interactive Closed-Loop Diff-Drive Demo:
#   - Rust/Bevy ECS host (`rust_gz_host --mode=rust-diff-drive`) orchestrating
#     real C++ Gazebo DART physics (`libgz_real_bevy_bridge.dylib`) with
#     `gz-sim-diff-drive-system` stripped in-memory
#   - Unmodified stock C++ Gazebo GUI (`gz sim -g`) connecting over gz-transport
#     (live 3D viewport + interactive Play / Pause / Step via UserCommands!)
#
# Usage:
#   ./run_diff_drive_gui_demo.sh [--render-engine ogre2|remote] [--paused] [--steps 0] [--no-build]
#
# Notes:
#   - Default `--render-engine ogre2` uses stock `gz sim -g` (Ogre2 viewport).
#   - `--render-engine remote` launches stock `gz sim -g` backed by Wire v2 embedded Bevy
#     (`libgz_bevy_renderer.dylib`) with zero Ogre2 loaded!
#   - Press Ctrl-C (or close the Gazebo GUI window) to stop cleanly.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROBE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="${WS_ROOT:-$(cd "${PROBE_DIR}/../../.." && pwd)}"
PIXI_BIN="${PIXI_BIN:-/opt/homebrew/bin/pixi}"
CARGO_BIN="${CARGO_BIN:-${HOME}/.cargo/bin/cargo}"
SETUP_ZSH="${WS_ROOT}/install/setup.zsh"

CPP_SRC="${PROBE_DIR}/cpp_real_bridge"
CPP_BUILD="${CPP_SRC}/build"
RUST_DIR="${PROBE_DIR}/rust_gz_host"
RUST_BIN="${RUST_DIR}/target/release/rust_gz_host"
DIFF_DRIVE_SDF="${WS_ROOT}/src/gz-sim/examples/worlds/diff_drive.sdf"
BEVY_LIB="${GZ_RENDERING_EMBEDDED_BACKEND_LIB:-${WS_ROOT}/src/gz-sim/external_renderer/bevy_renderer/target/release/libgz_bevy_renderer.dylib}"

if [[ "$(uname -s)" == "Darwin" ]]; then
  BRIDGE_LIB="${CPP_BUILD}/libgz_real_bevy_bridge.dylib"
else
  BRIDGE_LIB="${CPP_BUILD}/libgz_real_bevy_bridge.so"
fi

RENDER_ENGINE="ogre2"
PAUSED_FLAG=""
STEPS="0"
DO_BUILD=1
STRIP_PLUGIN="diff-drive"
EXTRA_GUI_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --render-engine) RENDER_ENGINE="$2"; shift 2 ;;
    --paused) PAUSED_FLAG="--paused"; shift ;;
    --steps) STEPS="$2"; shift 2 ;;
    --strip-plugin) STRIP_PLUGIN="$2"; shift 2 ;;
    --no-build) DO_BUILD=0; shift ;;
    -h|--help)
      sed -n '2,18p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *) EXTRA_GUI_ARGS+=("$1"); shift ;;
  esac
done

export PATH="/opt/homebrew/bin:${HOME}/.cargo/bin:${HOME}/.local/bin:${PATH}"
export GZ_IP="127.0.0.1"
export GZ_PARTITION="${GZ_PARTITION:-rust_diff_drive_gui_$$}"

if [[ "${DO_BUILD}" == "1" ]]; then
  echo "=== Building cpp_real_bridge & rust_gz_host ==="
  export CPP_SRC CPP_BUILD SETUP_ZSH
  "${PIXI_BIN}" run zsh <<'ZSH_BUILD'
set -eo pipefail
source "${SETUP_ZSH}"
set -u
if [[ ! -f "${CPP_BUILD}/build.ninja" ]]; then
  cmake -S "${CPP_SRC}" -B "${CPP_BUILD}" -G Ninja -DCMAKE_BUILD_TYPE=Release
fi
cmake --build "${CPP_BUILD}"
ZSH_BUILD
  "${CARGO_BIN}" build --release --manifest-path "${RUST_DIR}/Cargo.toml"
fi

for f in "${BRIDGE_LIB}" "${RUST_BIN}" "${DIFF_DRIVE_SDF}" "${SETUP_ZSH}"; do
  if [[ ! -e "${f}" ]]; then
    echo "ERROR: required path missing: ${f}" >&2
    exit 1
  fi
done

if [[ "${RENDER_ENGINE}" == "remote" && ! -e "${BEVY_LIB}" ]]; then
  echo "ERROR: --render-engine remote requires ${BEVY_LIB}" >&2
  exit 1
fi

echo "=== Launching Closed-Loop Rust/Bevy Diff-Drive + Stock C++ gz sim -g ==="
echo "SDF:           ${DIFF_DRIVE_SDF}"
echo "Strip plugin:  ${STRIP_PLUGIN} (gz-sim-diff-drive-system removed in-memory)"
echo "Render engine: ${RENDER_ENGINE}"
echo "GZ_PARTITION:  ${GZ_PARTITION}"
echo "GZ_IP:         ${GZ_IP}"
echo "Steps:         ${STEPS} (0 = run until Ctrl-C or GUI closes)"
echo ""

export SETUP_ZSH RUST_BIN BRIDGE_LIB DIFF_DRIVE_SDF RENDER_ENGINE PAUSED_FLAG STEPS STRIP_PLUGIN BEVY_LIB GZ_PARTITION

"${PIXI_BIN}" run zsh <<'ZSH_RUN'
set -eo pipefail
source "${SETUP_ZSH}"
set -u
export GZ_IP="127.0.0.1"

if [[ "${RENDER_ENGINE}" == "remote" ]]; then
  export GZ_RENDERING_EMBEDDED_BACKEND="bevy"
  export GZ_RENDERING_EMBEDDED_BACKEND_LIB="${BEVY_LIB}"
fi

HOST_PID=""
GUI_PID=""
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${GUI_PID}" ]] && kill -0 "${GUI_PID}" 2>/dev/null; then
    kill -TERM "${GUI_PID}" 2>/dev/null || true
    wait "${GUI_PID}" 2>/dev/null || true
  fi
  if [[ -n "${HOST_PID}" ]] && kill -0 "${HOST_PID}" 2>/dev/null; then
    kill -TERM "${HOST_PID}" 2>/dev/null || true
    wait "${HOST_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

HOST_CMD=(
  "${RUST_BIN}"
  --mode=rust-diff-drive
  --sdf "${DIFF_DRIVE_SDF}"
  --bridge-lib "${BRIDGE_LIB}"
  --strip-plugin "${STRIP_PLUGIN}"
  --steps "${STEPS}"
)
if [[ -n "${PAUSED_FLAG}" ]]; then
  HOST_CMD+=("${PAUSED_FLAG}")
fi
if [[ "${RENDER_ENGINE}" == "remote" ]]; then
  HOST_CMD+=(--render-engine remote)
fi

"${HOST_CMD[@]}" &
HOST_PID=$!

# Give the Rust/Bevy server ~1s to initialize SceneBroadcaster & UserCommands before GUI attaches.
sleep 1.0
if ! kill -0 "${HOST_PID}" 2>/dev/null; then
  echo "ERROR: rust_gz_host exited before GUI launch" >&2
  wait "${HOST_PID}"
  exit 1
fi

GUI_CMD=(gz sim -g --render-engine-gui "${RENDER_ENGINE}")
"${GUI_CMD[@]}" &
GUI_PID=$!

# Wait until the user closes the GUI window (or presses Ctrl-C, caught by trap).
wait "${GUI_PID}" || true
ZSH_RUN
