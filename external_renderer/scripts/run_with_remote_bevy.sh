#!/usr/bin/env bash
set -euo pipefail

# Launch any Gazebo SDF world using the Wire Protocol v2 gz-rendering-remote
# proxy engine (<render_engine>remote</render_engine> on server sensors +
# <engine>remote</engine> in MinimalScene/GzSceneManager GUI) backed by a
# single shared Bevy 0.20 photorealistic external renderer process
# (`gz_bevy_renderer --protocol v2`, universal Tier 1 CPU SHM viewport ring —
# works identically on macOS Metal and Linux Vulkan).
#
# Usage:
#   ./scripts/run_with_remote_bevy.sh [bevy flags...] <world.sdf> [extra gz sim args...]
#
# Bevy quality / photorealism flags (forwarded to gz_bevy_renderer --protocol v2):
#   --quality <low|medium|high|ultra>
#   --env-map <path.hdr|none|auto>
#   --ibl-intensity <lux>
#   --no-default-ibl
#   --gi <on|off>
#   --bloom <on|off>
#   --exposure-ev <ev100>
#   --tonemap-lut <path.cube>
#   --sun-angular-diameter <deg>
#   --sun-shadow-samples <N>
#   --target-fps <fps>
#   --width <px>  --height <px>
#   --session <name>  --endpoint <tcp/...>
#   --verbose
#
# Environment overrides:
#   GZ_RENDERING_REMOTE_SESSION=default
#   GZ_RENDERING_REMOTE_ENDPOINT=tcp/127.0.0.1:17447
#   GZ_RENDERING_REMOTE_ROLE=auto
#   GZ_RENDERING_REMOTE_TRANSPORT=shm
#   GZ_RENDERING_REMOTE_MANUAL=1     # Do not auto-launch gz_bevy_renderer
#   GZ_RENDERING_REMOTE_ARGS="..."   # Extra CLI args for gz_bevy_renderer
#   GZ_BEVY_QUALITY_PRESET / GZ_BEVY_IBL_HDR / GZ_BEVY_IBL_INTENSITY /
#   GZ_BEVY_GI / GZ_BEVY_EXPOSURE_EV / GZ_BEVY_TONEMAP_LUT

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${EXT_DIR}/../../.." && pwd)"
BEVY_BIN="${EXT_DIR}/bevy_renderer/target/release/gz_bevy_renderer"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 [bevy flags...] <world.sdf> [gz sim args...]" >&2
  exit 1
fi

export GZ_IP=127.0.0.1
export GZ_RENDERING_REMOTE_SESSION="${GZ_RENDERING_REMOTE_SESSION:-default}"
export GZ_RENDERING_REMOTE_ENDPOINT="${GZ_RENDERING_REMOTE_ENDPOINT:-tcp/127.0.0.1:17447}"
export GZ_RENDERING_REMOTE_ROLE="${GZ_RENDERING_REMOTE_ROLE:-auto}"
export GZ_RENDERING_REMOTE_TRANSPORT="${GZ_RENDERING_REMOTE_TRANSPORT:-shm}"

BEVY_EXTRA_ARGS=()
GZ_SIM_ARGS=()
WORLD_IN=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --quality|--quality-preset|--preset|--env-map|--ibl-hdr|--ibl-intensity|--gi|--bloom|--exposure-ev|--tonemap-lut|--sun-angular-diameter|--sun-shadow-samples|--target-fps|--fps|--width|--height|--client-timeout|--screenshot|--screenshot-after-frames|--max-frames)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      BEVY_EXTRA_ARGS+=("$1" "$2")
      shift 2
      ;;
    --session)
      if [[ $# -lt 2 ]]; then
        echo "Error: --session requires an argument" >&2
        exit 1
      fi
      export GZ_RENDERING_REMOTE_SESSION="$2"
      shift 2
      ;;
    --endpoint)
      if [[ $# -lt 2 ]]; then
        echo "Error: --endpoint requires an argument" >&2
        exit 1
      fi
      export GZ_RENDERING_REMOTE_ENDPOINT="$2"
      shift 2
      ;;
    --no-default-ibl|--exit-after-screenshot|--enable-default-viewport|--default-viewport|--verbose)
      BEVY_EXTRA_ARGS+=("$1")
      shift
      ;;
    --)
      shift
      while [[ $# -gt 0 ]]; do
        GZ_SIM_ARGS+=("$1")
        shift
      done
      ;;
    -*)
      GZ_SIM_ARGS+=("$1")
      shift
      ;;
    *)
      if [[ -z "${WORLD_IN}" ]]; then
        WORLD_IN="$1"
      else
        GZ_SIM_ARGS+=("$1")
      fi
      shift
      ;;
  esac
done

if [[ -z "${WORLD_IN}" ]]; then
  echo "Usage: $0 [bevy flags...] <world.sdf> [gz sim args...]" >&2
  exit 1
fi

if [[ -f "${WS_ROOT}/install/setup.sh" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "${WS_ROOT}/install/setup.sh"
  set -u
fi
export PATH="${WS_ROOT}/.pixi/envs/default/bin:${WS_ROOT}/install/bin:/opt/homebrew/bin:${HOME}/.local/bin:${PATH}"

WORLD_PATH="${WORLD_IN}"
if [[ ! -f "${WORLD_PATH}" && -f "${WS_ROOT}/src/gz-sim/examples/worlds/${WORLD_IN}" ]]; then
  WORLD_PATH="${WS_ROOT}/src/gz-sim/examples/worlds/${WORLD_IN}"
fi

# Populate GZ_SIM_RESOURCE_PATH BEFORE starting gz_bevy_renderer so both gz sim
# and Bevy's URI-first asset loader resolve world-relative glTF/textures/models.
WORLD_ABS=""
if [[ -f "${WORLD_PATH}" ]]; then
  WORLD_ABS="$(python3 -c 'import os,sys; print(os.path.abspath(sys.argv[1]))' "${WORLD_PATH}")"
  WORLD_DIR="$(dirname "${WORLD_ABS}")"
  EXTRA_RES="${WORLD_DIR}:${WORLD_DIR}/models"
  [[ -d "${WORLD_DIR}/assets" ]] && EXTRA_RES="${WORLD_DIR}/assets:${EXTRA_RES}"
  [[ -d "${WORLD_DIR}/.." ]] && EXTRA_RES="${EXTRA_RES}:$(cd "${WORLD_DIR}/.." && pwd)"
  [[ -d "${WORLD_DIR}/upgraded_models" ]] && EXTRA_RES="${WORLD_DIR}/upgraded_models:${EXTRA_RES}"
  [[ -d "${EXT_DIR}/warehouse_case_study/study/upgraded_models" ]] && EXTRA_RES="${EXTRA_RES}:${EXT_DIR}/warehouse_case_study/study/upgraded_models"
  export GZ_SIM_RESOURCE_PATH="${EXTRA_RES}:${GZ_SIM_RESOURCE_PATH:-}"
fi

TMP_WORLD=""
TMP_GUI=""
SERVER_PID=""

cleanup() {
  if [[ -n "${SERVER_PID}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill "${SERVER_PID}" 2>/dev/null || true
    wait "${SERVER_PID}" 2>/dev/null || true
  fi
  [[ -n "${TMP_WORLD}" && -f "${TMP_WORLD}" ]] && rm -f "${TMP_WORLD}"
  [[ -n "${TMP_GUI}" && -f "${TMP_GUI}" ]] && rm -f "${TMP_GUI}"
}
trap cleanup EXIT INT TERM

if [[ "${GZ_RENDERING_REMOTE_MANUAL:-0}" != "1" ]]; then
  if [[ ! -x "${BEVY_BIN}" ]]; then
    echo "Error: ${BEVY_BIN} not found. Build with:" >&2
    echo "  cargo build --release --manifest-path ${EXT_DIR}/bevy_renderer/Cargo.toml" >&2
    exit 1
  fi
  # shellcheck disable=SC2086
  "${BEVY_BIN}" \
    --protocol v2 \
    --session "${GZ_RENDERING_REMOTE_SESSION}" \
    --endpoint "${GZ_RENDERING_REMOTE_ENDPOINT}" \
    ${BEVY_EXTRA_ARGS[@]+"${BEVY_EXTRA_ARGS[@]}"} \
    ${GZ_RENDERING_REMOTE_ARGS:-} &
  SERVER_PID=$!
  sleep 0.6
  if ! kill -0 "${SERVER_PID}" 2>/dev/null; then
    echo "Error: gz_bevy_renderer --protocol v2 exited unexpectedly." >&2
    exit 1
  fi
fi

BASE_GUI_CFG="${WS_ROOT}/src/gz-sim/src/gui/gui.config"
if [[ ! -f "${BASE_GUI_CFG}" ]]; then
  BASE_GUI_CFG="${WS_ROOT}/install/share/gz/gz-sim11/gui/gui.config"
fi

GUI_ARGS=()
WORLD_TO_RUN="${WORLD_PATH}"

if [[ -n "${WORLD_ABS}" ]]; then
  TMP_WORLD="/tmp/gz_remote_bevy_world_$$.sdf"
  TMP_GUI="/tmp/gz_remote_bevy_gui_$$.config"

  python3 - "${WORLD_ABS}" "${TMP_WORLD}" "${BASE_GUI_CFG}" "${TMP_GUI}" \
    "${GZ_RENDERING_REMOTE_ENDPOINT}" "${GZ_RENDERING_REMOTE_SESSION}" \
    "${GZ_RENDERING_REMOTE_TRANSPORT}" "${GZ_RENDERING_REMOTE_ROLE}" <<'PY'
import re, sys

src_sdf, dst_sdf, src_gui, dst_gui, endpoint, session, transport, role = sys.argv[1:9]
text = open(src_sdf, "r", encoding="utf-8").read()

# Preserve camera_pose and horizontal_fov if present in the world's <gui> block
cam_pose = None
m = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", text)
if m:
    cam_pose = m.group(1).strip()

hfov = None
m2 = re.search(r"<horizontal_fov>\s*([^<]+?)\s*</horizontal_fov>", text)
if m2:
    hfov = m2.group(1).strip()

# Switch any Sensors system render_engine to remote
def patch_sensors_plugin(match):
    blk = match.group(0)
    if "<render_engine>" in blk:
        blk = re.sub(
            r"<render_engine>[^<]*</render_engine>",
            "<render_engine>remote</render_engine>",
            blk,
        )
    else:
        blk = blk.replace(
            "</plugin>",
            "  <render_engine>remote</render_engine>\n    </plugin>",
            1,
        )
    return blk

text = re.sub(
    r"<plugin\b[^>]*gz-sim-sensors-system[^>]*>.*?</plugin>",
    patch_sensors_plugin,
    text,
    flags=re.DOTALL,
)

# Remove embedded <gui>...</gui> so --gui-config supplies MinimalScene(remote)
text = re.sub(r"<gui\b[^>]*>.*?</gui>", "", text, flags=re.DOTALL)
open(dst_sdf, "w", encoding="utf-8").write(text)

gui_text = open(src_gui, "r", encoding="utf-8").read()
# Configure MinimalScene with engine=remote + session/endpoint/role (default: auto)
remote_tags = (
    "<engine>remote</engine>\n"
    f"  <remote_endpoint>{endpoint}</remote_endpoint>\n"
    f"  <remote_session>{session}</remote_session>\n"
    f"  <remote_role>{role}</remote_role>\n"
    f"  <frame_transport>{transport}</frame_transport>"
)
gui_text = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_text, count=1)
if cam_pose:
    gui_text = re.sub(
        r"<camera_pose>[^<]*</camera_pose>",
        f"<camera_pose>{cam_pose}</camera_pose>",
        gui_text,
        count=1,
    )
if hfov:
    if "<horizontal_fov>" in gui_text:
        gui_text = re.sub(
            r"<horizontal_fov>[^<]*</horizontal_fov>",
            f"<horizontal_fov>{hfov}</horizontal_fov>",
            gui_text,
            count=1,
        )
open(dst_gui, "w", encoding="utf-8").write(gui_text)
PY

  WORLD_TO_RUN="${TMP_WORLD}"
  GUI_ARGS=(--gui-config "${TMP_GUI}")
fi

gz sim ${GUI_ARGS[@]+"${GUI_ARGS[@]}"} "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
