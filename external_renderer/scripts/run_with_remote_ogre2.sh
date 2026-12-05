#!/usr/bin/env bash
set -euo pipefail

# Launch any Gazebo SDF world using the Wire Protocol v2 gz-rendering-remote
# proxy engine (<render_engine>remote</render_engine> on server sensors +
# <engine>remote</engine> in MinimalScene/GzSceneManager GUI) backed by a
# single shared gz_remote_ogre2_server process (universal Tier 1 CPU SHM
# viewport ring — works identically on macOS Metal and Linux OpenGL).
#
# Usage:
#   ./scripts/run_with_remote_ogre2.sh [server flags...] <world.sdf> [extra gz sim args...]
#
# Server / viewport flags:
#   --session <name>
#   --endpoint <tcp/...>
#   --width <px>  --height <px>
#   --target-fps <hz>
#   --backend <metal|opengl|vulkan>
#   --headless
#   --camera-pose "<x y z r p y>"   (or 6 numeric args)
#   --hfov <deg_or_rad>
#   --client-timeout <sec>
#   --screenshot-path <png>
#   --screenshot-after-frames <n>
#   --max-frames <n>
#   --no-settings-panel
#   --verbose
#
# Environment overrides:
#   GZ_RENDERING_REMOTE_SESSION=default
#   GZ_RENDERING_REMOTE_ENDPOINT=tcp/127.0.0.1:17447
#   GZ_RENDERING_REMOTE_ROLE=auto
#   GZ_RENDERING_REMOTE_TRANSPORT=shm
#   GZ_RENDERING_REMOTE_MANUAL=1     # Do not auto-launch gz_remote_ogre2_server
#   GZ_RENDERING_REMOTE_ARGS="..."   # Extra CLI args for gz_remote_ogre2_server

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${EXT_DIR}/../../.." && pwd)"
BUILD_DIR="${EXT_DIR}/build"
SERVER_BIN="${BUILD_DIR}/gz_remote_ogre2_server"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 [server flags...] <world.sdf> [gz sim args...]" >&2
  exit 1
fi

export GZ_IP=127.0.0.1
export GZ_RENDERING_REMOTE_SESSION="${GZ_RENDERING_REMOTE_SESSION:-default}"
export GZ_RENDERING_REMOTE_ENDPOINT="${GZ_RENDERING_REMOTE_ENDPOINT:-tcp/127.0.0.1:17447}"
export GZ_RENDERING_REMOTE_TRANSPORT="${GZ_RENDERING_REMOTE_TRANSPORT:-shm}"
# Keep GZ_RENDERING_REMOTE_ROLE unset in env so gz-sim Sensors defaults to
# "authoritative", while MinimalScene receives <remote_role> via gui.config.
GUI_REMOTE_ROLE="${GZ_RENDERING_REMOTE_ROLE:-auto}"

SERVER_EXTRA_ARGS=()
GZ_SIM_ARGS=()
WORLD_IN=""
CLI_CAM_POSE=""
CLI_HFOV=""
INCLUDE_SETTINGS_PANEL=1
if [[ "${GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL:-0}" == "1" ]]; then
  INCLUDE_SETTINGS_PANEL=0
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --width|--height|--target-fps|--backend|--client-timeout|--screenshot-path|--screenshot-after-frames|--max-frames)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      SERVER_EXTRA_ARGS+=("$1" "$2")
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
    --camera-pose)
      _num_re='^-?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?$'
      if [[ $# -ge 7 ]] && [[ "$2" =~ $_num_re ]] && [[ "$3" =~ $_num_re ]] && [[ "$4" =~ $_num_re ]] && [[ "$5" =~ $_num_re ]] && [[ "$6" =~ $_num_re ]] && [[ "$7" =~ $_num_re ]]; then
        CLI_CAM_POSE="$2 $3 $4 $5 $6 $7"
        SERVER_EXTRA_ARGS+=(--camera-pose "$2" "$3" "$4" "$5" "$6" "$7")
        shift 7
      elif [[ $# -ge 2 ]]; then
        CLI_CAM_POSE="$2"
        read -r -a _pose_toks <<< "$2"
        if [[ ${#_pose_toks[@]} -eq 6 ]]; then
          SERVER_EXTRA_ARGS+=(--camera-pose "${_pose_toks[@]}")
        fi
        shift 2
      else
        echo "Error: --camera-pose requires a pose string or 6 numbers" >&2
        exit 1
      fi
      ;;
    --hfov|--camera-hfov)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      CLI_HFOV="$2"
      SERVER_EXTRA_ARGS+=(--camera-hfov "$2")
      shift 2
      ;;
    --no-settings-panel)
      INCLUDE_SETTINGS_PANEL=0
      shift
      ;;
    --headless|--default-viewport|--verbose)
      SERVER_EXTRA_ARGS+=("$1")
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
  echo "Usage: $0 [server flags...] <world.sdf> [gz sim args...]" >&2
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
elif [[ ! -f "${WORLD_PATH}" && -f "${EXT_DIR}/${WORLD_IN}" ]]; then
  WORLD_PATH="${EXT_DIR}/${WORLD_IN}"
fi

# Populate GZ_SIM_RESOURCE_PATH BEFORE starting gz_remote_ogre2_server so both
# gz sim and the external server's URI-first asset loader resolve relative assets.
WORLD_ABS=""
EXTRA_RES=""
append_res() {
  local dir="$1"
  if [[ -d "${dir}" ]]; then
    if [[ -n "${EXTRA_RES}" ]]; then
      EXTRA_RES="${EXTRA_RES}:${dir}"
    else
      EXTRA_RES="${dir}"
    fi
  fi
}

if [[ -f "${WORLD_PATH}" ]]; then
  WORLD_ABS="$(python3 -c 'import os,sys; print(os.path.abspath(sys.argv[1]))' "${WORLD_PATH}")"
  WORLD_DIR="$(dirname "${WORLD_ABS}")"
  append_res "${WORLD_DIR}"
  append_res "${WORLD_DIR}/models"
  append_res "${WORLD_DIR}/assets"
  append_res "$(cd "${WORLD_DIR}/.." && pwd)"
  append_res "${WORLD_DIR}/upgraded_models"
fi
append_res "${EXT_DIR}/warehouse_case_study/study/upgraded_models"
append_res "${EXT_DIR}/examples/robotics_render_comparison"
append_res "${EXT_DIR}/examples/gltf_showcase"

if [[ -n "${EXTRA_RES}" ]]; then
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
  if [[ ! -x "${SERVER_BIN}" ]]; then
    echo "Error: ${SERVER_BIN} not found. Build external_renderer first." >&2
    exit 1
  fi
  # shellcheck disable=SC2086
  "${SERVER_BIN}" \
    --session "${GZ_RENDERING_REMOTE_SESSION}" \
    --endpoint "${GZ_RENDERING_REMOTE_ENDPOINT}" \
    ${SERVER_EXTRA_ARGS[@]+"${SERVER_EXTRA_ARGS[@]}"} \
    ${GZ_RENDERING_REMOTE_ARGS:-} &
  SERVER_PID=$!
  sleep 0.5
  if ! kill -0 "${SERVER_PID}" 2>/dev/null; then
    echo "Error: gz_remote_ogre2_server exited unexpectedly." >&2
    exit 1
  fi
fi

BASE_GUI_CFG="${WS_ROOT}/install/share/gz/gz-sim/gui/gui.config"
if [[ ! -f "${BASE_GUI_CFG}" ]]; then
  BASE_GUI_CFG="${WS_ROOT}/src/gz-sim/src/gui/gui.config"
fi
if [[ ! -f "${BASE_GUI_CFG}" ]]; then
  BASE_GUI_CFG="${WS_ROOT}/install/share/gz/gz-sim11/gui/gui.config"
fi

GUI_ARGS=()
WORLD_TO_RUN="${WORLD_PATH}"

if [[ -n "${WORLD_ABS}" ]]; then
  TMP_WORLD="/tmp/gz_remote_ogre2_world_$$.sdf"
  TMP_GUI="/tmp/gz_remote_ogre2_gui_$$.config"

  python3 - "${WORLD_ABS}" "${TMP_WORLD}" "${BASE_GUI_CFG}" "${TMP_GUI}" \
    "${GZ_RENDERING_REMOTE_ENDPOINT}" "${GZ_RENDERING_REMOTE_SESSION}" \
    "${GZ_RENDERING_REMOTE_TRANSPORT}" "${GUI_REMOTE_ROLE}" \
    "${CLI_CAM_POSE}" "${CLI_HFOV}" "${INCLUDE_SETTINGS_PANEL}" <<'PY'
import math, re, sys

(
    src_sdf, dst_sdf, src_gui, dst_gui,
    endpoint, session, transport, role,
    cli_pose, cli_hfov, include_settings_panel,
) = sys.argv[1:12]

text = open(src_sdf, "r", encoding="utf-8").read()

# Extract camera_pose / hfov from <gui> or legacy ExternalRendererSystem before stripping
cam_pose = cli_pose.strip() or None
if not cam_pose:
    m = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", text)
    if m:
        cam_pose = m.group(1).strip()

hfov_raw = cli_hfov.strip() or None
if not hfov_raw:
    gui_m = re.search(r"<gui\b[^>]*>(.*?)</gui>", text, flags=re.DOTALL)
    if gui_m:
        m_hf = re.search(r"<horizontal_fov>\s*([^<]+?)\s*</horizontal_fov>", gui_m.group(1))
        if m_hf:
            hfov_raw = m_hf.group(1).strip()
if not hfov_raw:
    m_chf = re.search(r"<camera_hfov>\s*([^<]+?)\s*</camera_hfov>", text)
    if m_chf:
        hfov_raw = m_chf.group(1).strip()

hfov_deg = None
if hfov_raw:
    try:
        val = float(hfov_raw)
        hfov_deg = math.degrees(val) if val <= 3.2 else val
    except ValueError:
        hfov_deg = None

# Strip legacy v1 ExternalRendererSystem plugin block if present (e.g. warehouse_bevy.sdf)
text = re.sub(
    r"<plugin\b[^>]*gz-sim-external-renderer-system[^>]*>.*?</plugin>",
    "",
    text,
    flags=re.DOTALL,
)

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
gui_text = gui_text.replace("<width>1000</width>", "<width>1280</width>", 1)
gui_text = gui_text.replace("<height>845</height>", "<height>780</height>", 1)

# Configure MinimalScene with engine=remote + session/endpoint/role (default: auto)
remote_tags = (
    "<engine>remote</engine>\n"
    f"  <remote_endpoint>{endpoint}</remote_endpoint>\n"
    f"  <remote_session>{session}</remote_session>\n"
    f"  <remote_role>{role}</remote_role>\n"
    f"  <frame_transport>{transport}</frame_transport>"
)
gui_text = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_text, count=1)

extra_cam_tags = []
if cam_pose:
    extra_cam_tags.append(f"<camera_pose>{cam_pose}</camera_pose>")
else:
    m_def = re.search(r"<camera_pose>([^<]+)</camera_pose>", gui_text)
    if m_def:
        extra_cam_tags.append(f"<camera_pose>{m_def.group(1)}</camera_pose>")
if hfov_deg is not None:
    extra_cam_tags.append(f"<horizontal_fov>{hfov_deg:.2f}</horizontal_fov>")
extra_cam_tags.append("<camera_clip><near>0.05</near><far>200</far></camera_clip>")

if "<camera_pose>" in gui_text:
    gui_text = re.sub(
        r"<camera_pose>[^<]*</camera_pose>",
        "\n  ".join(extra_cam_tags),
        gui_text,
        count=1,
    )

if include_settings_panel == "1" and 'filename="RemoteRenderSettings"' not in gui_text:
    settings_plugin = (
        '<!-- Remote render settings -->\n'
        '<plugin filename="RemoteRenderSettings" name="Remote Render Settings">\n'
        '  <gz-gui>\n'
        '    <title>Remote Render Settings</title>\n'
        '    <property type="bool" key="showTitleBar">true</property>\n'
        '    <property type="string" key="state">docked</property>\n'
        '  </gz-gui>\n'
        '</plugin>\n\n'
    )
    if '<plugin filename="ComponentInspector"' in gui_text:
        gui_text = gui_text.replace(
            '<plugin filename="ComponentInspector"',
            settings_plugin + '<plugin filename="ComponentInspector"',
            1,
        )
    elif '<plugin filename="EntityTree"' in gui_text:
        gui_text = gui_text.replace(
            '<plugin filename="EntityTree"',
            settings_plugin + '<plugin filename="EntityTree"',
            1,
        )
    else:
        gui_text = gui_text.rstrip() + "\n\n" + settings_plugin

open(dst_gui, "w", encoding="utf-8").write(gui_text)
PY

  WORLD_TO_RUN="${TMP_WORLD}"
  GUI_ARGS=(--gui-config "${TMP_GUI}")
fi

gz sim --render-engine remote ${GUI_ARGS[@]+"${GUI_ARGS[@]}"} "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
