#!/usr/bin/env bash
set -euo pipefail

# Launch any Gazebo SDF world using the unified Wire Protocol v2 intra-process
# embedded renderer (`<render_engine>remote</render_engine>` loading
# `libgz_embedded_filament` or `libgz_bevy_renderer` in-process on headless
# background Metal/Vulkan threads via InProcBus + InProcHeap rings).
#
# Supports three GUI topologies:
#   --gui-mode local     (default) Single-process `gz sim` (Server + Qt GUI in 1
#                        process; Qt owns macOS main thread, Filament/Bevy run on
#                        background threads, GUI connects over `inproc://<session>`).
#   --gui-mode external  Headless `gz sim -s` running dual-homed embedded backend
#                        (`inproc://<session>+tcp/127.0.0.1:17447`) + separate
#                        detachable `gz sim -g` GUI over Zenoh + Tier 1 SHM.
#   --gui-mode none      Headless `gz sim -s` only (optionally dual-homed when
#                        `--external-endpoint` is provided so external `gz sim -g`
#                        or `ws_bridge` can attach/detach at any time).
#
# Usage:
#   ./scripts/run_with_embedded.sh [embedded flags...] <world.sdf> [extra gz sim args...]
#
# Flags:
#   --backend <filament|bevy>                 (default: filament)
#   --backend-lib <path>                      Explicit path to plugin .dylib/.so
#   --quality <low|medium|high|ultra>         Primary quality tier (alias: --preset)
#   --sensor-workers <N>                      Spawn N in-process sensor workers (default: 0)
#   --sensor-quality <low|medium|high|ultra>  Quality tier for sensor workers
#   --gui-mode <local|external|none>          GUI topology (default: local)
#   --external-endpoint <tcp/host:port>       Expose dual-homed Zenoh listener for external GUIs
#   --session <name>                          Wire v2 session / InProcBus name (default: default)
#   --env-map <path.hdr|none>                 Runtime HDRI map (alias: --ibl-hdr)
#   --ibl-intensity <lux>                     Physical IBL illuminance in lux
#   --exposure-ev <ev100>                     Physical EV100 exposure (default: 9.7)
#   --gi <on|off>                             Toggle GI / GTAO+SSCT
#   --bloom <on|off>                          Toggle HDR bloom
#   --tonemap-lut <path.cube>                 Optional AgX 3D LUT (Bevy)
#   --no-default-ibl                          Disable procedural studio IBL fallback
#   --camera-pose "<x y z r p y>"             Override MinimalScene initial camera pose
#   --hfov <rad_or_deg>                       Override MinimalScene horizontal FOV
#   --no-settings-panel                       Omit docked RemoteRenderSettings GUI panel
#   --verbose                                 Enable verbose embedded backend logging
#   --dry-run                                 Print resolved env & commands without launching

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${EXT_DIR}/../../.." && pwd)"

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 [--backend filament|bevy] [--quality tier] [--sensor-workers N] [--gui-mode local|external|none] <world.sdf> [gz sim args...]" >&2
  exit 1
fi

export GZ_IP=127.0.0.1

BACKEND="${GZ_RENDERING_EMBEDDED_BACKEND:-filament}"
BACKEND_LIB="${GZ_RENDERING_EMBEDDED_BACKEND_LIB:-}"
SESSION="${GZ_RENDERING_REMOTE_SESSION:-default}"
PRIMARY_QUALITY="${GZ_RENDERING_EMBEDDED_QUALITY:-}"
SENSOR_WORKERS="${GZ_RENDERING_EMBEDDED_SENSOR_WORKERS:-0}"
SENSOR_QUALITY="${GZ_RENDERING_EMBEDDED_SENSOR_QUALITY:-}"
GUI_MODE="local"
GUI_MODE_EXPLICIT=0
EXTERNAL_ENDPOINT="${GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT:-}"
ENV_MAP="${GZ_RENDERING_EMBEDDED_ENV_MAP:-}"
IBL_INTENSITY="${GZ_RENDERING_EMBEDDED_IBL_INTENSITY:-}"
EXPOSURE_EV="${GZ_RENDERING_EMBEDDED_EXPOSURE_EV:-}"
GI_MODE="${GZ_RENDERING_EMBEDDED_GI:-}"
BLOOM_MODE="${GZ_RENDERING_EMBEDDED_BLOOM:-}"
TONEMAP_LUT="${GZ_RENDERING_EMBEDDED_TONEMAP_LUT:-}"
NO_DEFAULT_IBL="${GZ_RENDERING_EMBEDDED_NO_DEFAULT_IBL:-0}"
VERBOSE="${GZ_RENDERING_EMBEDDED_VERBOSE:-0}"
CLI_CAM_POSE=""
CLI_HFOV=""
DRY_RUN=0
HAS_CLI_ENV_MAP=0
HAS_CLI_IBL_INTENSITY=0
REMOTE_GUI_ROLE="${GZ_RENDERING_REMOTE_ROLE:-auto}"
INCLUDE_SETTINGS_PANEL=1
if [[ "${GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL:-0}" == "1" ]]; then
  INCLUDE_SETTINGS_PANEL=0
fi

GZ_SIM_ARGS=()
WORLD_IN=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --backend)
      if [[ $# -lt 2 ]]; then echo "Error: --backend requires an argument" >&2; exit 1; fi
      BACKEND="$2"
      shift 2
      ;;
    --backend-lib)
      if [[ $# -lt 2 ]]; then echo "Error: --backend-lib requires an argument" >&2; exit 1; fi
      BACKEND_LIB="$2"
      shift 2
      ;;
    --quality|--quality-preset|--preset)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      PRIMARY_QUALITY="$2"
      shift 2
      ;;
    --sensor-workers)
      if [[ $# -lt 2 ]]; then echo "Error: --sensor-workers requires an integer" >&2; exit 1; fi
      SENSOR_WORKERS="$2"
      shift 2
      ;;
    --sensor-quality)
      if [[ $# -lt 2 ]]; then echo "Error: --sensor-quality requires a quality tier" >&2; exit 1; fi
      SENSOR_QUALITY="$2"
      shift 2
      ;;
    --gui-mode)
      if [[ $# -lt 2 ]]; then echo "Error: --gui-mode requires local|external|none" >&2; exit 1; fi
      GUI_MODE="$2"
      GUI_MODE_EXPLICIT=1
      shift 2
      ;;
    --external-endpoint|--endpoint)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an endpoint (e.g. tcp/127.0.0.1:17447)" >&2; exit 1; fi
      EXTERNAL_ENDPOINT="$2"
      shift 2
      ;;
    --session)
      if [[ $# -lt 2 ]]; then echo "Error: --session requires an argument" >&2; exit 1; fi
      SESSION="$2"
      shift 2
      ;;
    --env-map|--ibl-hdr)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      ENV_MAP="$2"
      HAS_CLI_ENV_MAP=1
      shift 2
      ;;
    --ibl-intensity)
      if [[ $# -lt 2 ]]; then echo "Error: --ibl-intensity requires an argument" >&2; exit 1; fi
      IBL_INTENSITY="$2"
      HAS_CLI_IBL_INTENSITY=1
      shift 2
      ;;
    --exposure-ev)
      if [[ $# -lt 2 ]]; then echo "Error: --exposure-ev requires an argument" >&2; exit 1; fi
      EXPOSURE_EV="$2"
      shift 2
      ;;
    --gi)
      if [[ $# -lt 2 ]]; then echo "Error: --gi requires on|off|true|false|1|0" >&2; exit 1; fi
      case "$2" in
        on|ON|On|true|TRUE|True|yes|YES|1) GI_MODE="1" ;;
        off|OFF|Off|false|FALSE|False|no|NO|0) GI_MODE="0" ;;
        *) GI_MODE="$2" ;;
      esac
      shift 2
      ;;
    --bloom)
      if [[ $# -lt 2 ]]; then echo "Error: --bloom requires on|off|true|false|1|0" >&2; exit 1; fi
      case "$2" in
        on|ON|On|true|TRUE|True|yes|YES|1) BLOOM_MODE="1" ;;
        off|OFF|Off|false|FALSE|False|no|NO|0) BLOOM_MODE="0" ;;
        *) BLOOM_MODE="$2" ;;
      esac
      shift 2
      ;;
    --tonemap-lut)
      if [[ $# -lt 2 ]]; then echo "Error: --tonemap-lut requires a path" >&2; exit 1; fi
      TONEMAP_LUT="$2"
      shift 2
      ;;
    --no-default-ibl)
      NO_DEFAULT_IBL=1
      HAS_CLI_ENV_MAP=1
      shift
      ;;
    --camera-pose)
      if [[ $# -lt 2 ]]; then echo "Error: --camera-pose requires an argument" >&2; exit 1; fi
      if [[ "$2" == *" "* || "$2" == *","* ]]; then
        CLI_CAM_POSE="$2"
        shift 2
      elif [[ $# -ge 7 ]]; then
        CLI_CAM_POSE="$2 $3 $4 $5 $6 $7"
        shift 7
      else
        echo "Error: --camera-pose expects \"x y z r p y\" or 6 floats" >&2
        exit 1
      fi
      ;;
    --hfov|--camera-hfov)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      CLI_HFOV="$2"
      shift 2
      ;;
    --no-settings-panel)
      INCLUDE_SETTINGS_PANEL=0
      shift
      ;;
    --verbose)
      VERBOSE=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      sed -n '3,41p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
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
  echo "Error: missing <world.sdf> argument." >&2
  exit 1
fi

case "${BACKEND}" in
  filament|bevy) ;;
  *)
    echo "Error: --backend must be 'filament' or 'bevy', got '${BACKEND}'" >&2
    exit 1
    ;;
esac

if ! [[ "${SENSOR_WORKERS}" =~ ^[0-9]+$ ]]; then
  echo "Error: --sensor-workers must be a non-negative integer, got '${SENSOR_WORKERS}'" >&2
  exit 1
fi

# Detect -s in forwarded gz sim args when --gui-mode was not explicitly set
HAS_SERVER_ONLY_FLAG=0
if [[ ${#GZ_SIM_ARGS[@]} -gt 0 ]]; then
  for a in "${GZ_SIM_ARGS[@]}"; do
    if [[ "${a}" == "-s" || "${a}" == "--server" ]]; then
      HAS_SERVER_ONLY_FLAG=1
    fi
  done
fi
if [[ "${HAS_SERVER_ONLY_FLAG}" == "1" && "${GUI_MODE_EXPLICIT}" == "0" ]]; then
  GUI_MODE="none"
fi

case "${GUI_MODE}" in
  local|external|none) ;;
  *)
    echo "Error: --gui-mode must be 'local', 'external', or 'none', got '${GUI_MODE}'" >&2
    exit 1
    ;;
esac

if [[ "${GUI_MODE}" == "external" && -z "${EXTERNAL_ENDPOINT}" ]]; then
  EXTERNAL_ENDPOINT="tcp/127.0.0.1:17447"
fi

# Normalize GI/Bloom env vars if inherited from environment ("on"/"off" -> "1"/"0")
case "${GI_MODE}" in
  on|ON|On|true|TRUE|True|yes|YES|1) GI_MODE="1" ;;
  off|OFF|Off|false|FALSE|False|no|NO|0) GI_MODE="0" ;;
esac
case "${BLOOM_MODE}" in
  on|ON|On|true|TRUE|True|yes|YES|1) BLOOM_MODE="1" ;;
  off|OFF|Off|false|FALSE|False|no|NO|0) BLOOM_MODE="0" ;;
esac

if [[ -f "${WS_ROOT}/install/setup.sh" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "${WS_ROOT}/install/setup.sh"
  set -u
fi
export PATH="${WS_ROOT}/.pixi/envs/default/bin:${WS_ROOT}/install/bin:/opt/homebrew/bin:${HOME}/.local/bin:${PATH}"

# Resolve embedded backend plugin path if not explicitly provided
if [[ -z "${BACKEND_LIB}" ]]; then
  if [[ "$(uname -s)" == "Darwin" ]]; then
    LIB_EXT="dylib"
  else
    LIB_EXT="so"
  fi
  if [[ "${BACKEND}" == "filament" ]]; then
    for cand in \
      "${WS_ROOT}/install/lib/libgz_embedded_filament.${LIB_EXT}" \
      "${EXT_DIR}/build/libgz_embedded_filament.${LIB_EXT}"; do
      if [[ -f "${cand}" ]]; then
        BACKEND_LIB="${cand}"
        break
      fi
    done
  else
    for cand in \
      "${EXT_DIR}/bevy_renderer/target/release/libgz_bevy_renderer.${LIB_EXT}" \
      "${WS_ROOT}/install/lib/libgz_bevy_renderer.${LIB_EXT}"; do
      if [[ -f "${cand}" ]]; then
        BACKEND_LIB="${cand}"
        break
      fi
    done
  fi
fi

if [[ "${DRY_RUN}" == "0" && -n "${BACKEND_LIB}" && ! -f "${BACKEND_LIB}" ]]; then
  echo "Error: embedded backend library not found: ${BACKEND_LIB}" >&2
  exit 1
fi

WORLD_PATH="${WORLD_IN}"
if [[ ! -f "${WORLD_PATH}" ]]; then
  for wdir in \
    "${WS_ROOT}/src/gz-sim/examples/worlds" \
    "${WS_ROOT}/install/share/gz/gz-sim/worlds" \
    "${WS_ROOT}/install/share/gz/gz-sim11/worlds"; do
    if [[ -f "${wdir}/${WORLD_IN}" ]]; then
      WORLD_PATH="${wdir}/${WORLD_IN}"
      break
    fi
  done
fi

# Populate GZ_SIM_RESOURCE_PATH BEFORE starting gz sim so embedded URI-first asset
# loaders resolve world-relative and model:// assets cleanly.
WORLD_ABS=""
EXTRA_RES=""
if [[ -f "${WORLD_PATH}" ]]; then
  WORLD_ABS="$(python3 -c 'import os,sys; print(os.path.abspath(sys.argv[1]))' "${WORLD_PATH}")"
  WORLD_DIR="$(dirname "${WORLD_ABS}")"
  EXTRA_RES="${WORLD_DIR}:${WORLD_DIR}/models"
  [[ -d "${WORLD_DIR}/assets" ]] && EXTRA_RES="${WORLD_DIR}/assets:${EXTRA_RES}"
  [[ -d "${WORLD_DIR}/.." ]] && EXTRA_RES="${EXTRA_RES}:$(cd "${WORLD_DIR}/.." && pwd)"
  [[ -d "${WORLD_DIR}/upgraded_models" ]] && EXTRA_RES="${WORLD_DIR}/upgraded_models:${EXTRA_RES}"
fi
for d in \
  "${EXT_DIR}/warehouse_case_study/study/upgraded_models" \
  "${EXT_DIR}/examples/robotics_render_comparison" \
  "${EXT_DIR}/examples/gltf_showcase"; do
  if [[ -d "${d}" ]]; then
    EXTRA_RES="${EXTRA_RES:+${EXTRA_RES}:}${d}"
  fi
done
if [[ -n "${EXTRA_RES}" ]]; then
  export GZ_SIM_RESOURCE_PATH="${EXTRA_RES}:${GZ_SIM_RESOURCE_PATH:-}"
fi

BASE_GUI_CFG="${WS_ROOT}/src/gz-sim/src/gui/gui.config"
if [[ ! -f "${BASE_GUI_CFG}" ]]; then
  BASE_GUI_CFG="${WS_ROOT}/install/share/gz/gz-sim11/gui/gui.config"
fi
if [[ ! -f "${BASE_GUI_CFG}" ]]; then
  BASE_GUI_CFG="${WS_ROOT}/install/share/gz/gz-sim/gui/gui.config"
fi

INPROC_ENDPOINT="inproc://${SESSION}"
DEFAULT_EXT_EP="${EXTERNAL_ENDPOINT:-tcp/127.0.0.1:17447}"
HAS_SENSORS_PLUGIN=0

TMP_WORLD=""
TMP_GUI=""
TMP_META=""
SERVER_PID=""

cleanup() {
  if [[ -n "${SERVER_PID}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill "${SERVER_PID}" 2>/dev/null || true
    wait "${SERVER_PID}" 2>/dev/null || true
  fi
  [[ -n "${TMP_WORLD}" && -f "${TMP_WORLD}" ]] && rm -f "${TMP_WORLD}"
  [[ -n "${TMP_GUI}" && -f "${TMP_GUI}" ]] && rm -f "${TMP_GUI}"
  [[ -n "${TMP_META}" && -f "${TMP_META}" ]] && rm -f "${TMP_META}"
}
trap cleanup EXIT INT TERM

WORLD_TO_RUN="${WORLD_PATH}"
GUI_ARGS=()

if [[ -n "${WORLD_ABS}" ]]; then
  TMP_WORLD="/tmp/gz_embedded_${BACKEND}_world_$$.sdf"
  TMP_GUI="/tmp/gz_embedded_${BACKEND}_gui_$$.config"
  TMP_META="/tmp/gz_embedded_${BACKEND}_meta_$$.env"

  python3 - "${WORLD_ABS}" "${TMP_WORLD}" "${BASE_GUI_CFG}" "${TMP_GUI}" "${TMP_META}" \
    "${INPROC_ENDPOINT}" "${DEFAULT_EXT_EP}" "${GUI_MODE}" "${SESSION}" "shm" "${REMOTE_GUI_ROLE}" \
    "${HAS_CLI_ENV_MAP}" "${HAS_CLI_IBL_INTENSITY}" \
    "${CLI_CAM_POSE}" "${CLI_HFOV}" "${INCLUDE_SETTINGS_PANEL}" <<'PY'
import math, os, re, shlex, sys

(
    src_sdf, dst_sdf, src_gui, dst_gui, dst_meta,
    inproc_endpoint, ext_endpoint, gui_mode, session, transport, role,
    has_cli_env_map, has_cli_ibl_intensity,
    cli_cam_pose, cli_hfov, include_settings_panel,
) = sys.argv[1:17]

world_dir = os.path.dirname(os.path.abspath(src_sdf))
text = open(src_sdf, "r", encoding="utf-8").read()

# 1. Extract metadata from legacy ExternalRendererSystem plugin if present, then strip it.
ext_env_map = None
ext_env_intensity = None
ext_cam_pose = None
ext_cam_hfov = None

ext_re = re.compile(
    r"<plugin\b[^>]*gz-sim-external-renderer-system[^>]*>(.*?)</plugin>",
    flags=re.DOTALL,
)
for m in ext_re.finditer(text):
    blk = m.group(1)
    m_env = re.search(r"<environment_map>\s*([^<]+?)\s*</environment_map>", blk)
    if m_env and not ext_env_map:
        raw_env = m_env.group(1).strip()
        cand = raw_env if os.path.isabs(raw_env) else os.path.join(world_dir, raw_env)
        ext_env_map = cand if os.path.isfile(cand) else raw_env
    m_int = re.search(r"<environment_intensity>\s*([^<]+?)\s*</environment_intensity>", blk)
    if m_int and not ext_env_intensity:
        ext_env_intensity = m_int.group(1).strip()
    m_cp = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", blk)
    if m_cp and not ext_cam_pose:
        ext_cam_pose = m_cp.group(1).strip()
    m_hf = re.search(r"<camera_hfov>\s*([^<]+?)\s*</camera_hfov>", blk)
    if m_hf and not ext_cam_hfov:
        ext_cam_hfov = m_hf.group(1).strip()

text = ext_re.sub("", text)

# 2. Extract camera_pose / horizontal_fov / <sky> before stripping embedded <gui>
scene_m = re.search(r"<scene\b[^>]*>(.*?)</scene>", text, flags=re.DOTALL)
sdf_has_sky = bool(scene_m and re.search(r"<sky\b", scene_m.group(1)))
gui_cam_pose = None
gui_hfov = None
m_gui_cp = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", text)
if m_gui_cp:
    gui_cam_pose = m_gui_cp.group(1).strip()
m_gui_hf = re.search(r"<horizontal_fov>\s*([^<]+?)\s*</horizontal_fov>", text)
if m_gui_hf:
    gui_hfov = m_gui_hf.group(1).strip()

has_sensors_plugin = bool(re.search(r"<plugin\b[^>]*gz-sim-sensors-system[^>]*>", text))

# Note: `gz sim` launches `gz-sim-main` (server) and `gz-sim-gui-client` (GUI) as
# two OS processes. When the world has gz-sim-sensors-system, `gz-sim-main` hosts
# the embedded renderer dual-homed (`inproc://<session>+<ext_endpoint>`) and
# `gz-sim-gui-client` attaches over `<ext_endpoint>` + SHM (1 shared scene, zero
# duplicate renderers). When the world has NO sensors plugin, `gz-sim-gui-client`
# hosts the embedded renderer directly in-process over `inproc://<session>`!
if gui_mode == "external" or (gui_mode == "local" and has_sensors_plugin):
    gui_endpoint = ext_endpoint
else:
    gui_endpoint = inproc_endpoint

# Switch Sensors render_engine to remote and clear any stale <sensor_endpoints>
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
    blk = re.sub(r"\s*<sensor_endpoints>[^<]*</sensor_endpoints>", "", blk)
    return blk

text = re.sub(
    r"<plugin\b[^>]*gz-sim-sensors-system[^>]*>.*?</plugin>",
    patch_sensors_plugin,
    text,
    flags=re.DOTALL,
)

# Remove embedded <gui>...</gui> so --gui-config controls MinimalScene(remote)
text = re.sub(r"<gui\b[^>]*>.*?</gui>", "", text, flags=re.DOTALL)
open(dst_sdf, "w", encoding="utf-8").write(text)

eff_cam_pose = cli_cam_pose.strip() or gui_cam_pose or ext_cam_pose
eff_hfov_raw = cli_hfov.strip() or gui_hfov or ext_cam_hfov
eff_hfov_deg = None
if eff_hfov_raw:
    try:
        v = float(eff_hfov_raw)
        eff_hfov_deg = math.degrees(v) if v <= 3.15 else v
    except ValueError:
        eff_hfov_deg = None

gui_text = open(src_gui, "r", encoding="utf-8").read()
remote_tags = (
    "<engine>remote</engine>\n"
    f"  <remote_endpoint>{gui_endpoint}</remote_endpoint>\n"
    f"  <remote_session>{session}</remote_session>\n"
    f"  <remote_role>{role}</remote_role>\n"
    f"  <frame_transport>{transport}</frame_transport>"
)
if sdf_has_sky and "<sky>" not in gui_text:
    remote_tags += "\n  <sky>true</sky>"
gui_text = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_text, count=1)
if eff_cam_pose:
    if "<camera_pose>" in gui_text:
        gui_text = re.sub(
            r"<camera_pose>[^<]*</camera_pose>",
            f"<camera_pose>{eff_cam_pose}</camera_pose>",
            gui_text,
            count=1,
        )
    else:
        gui_text = gui_text.replace(
            "</plugin>",
            f"  <camera_pose>{eff_cam_pose}</camera_pose>\n</plugin>",
            1,
        )
if eff_hfov_deg is not None:
    if "<horizontal_fov>" in gui_text:
        gui_text = re.sub(
            r"<horizontal_fov>[^<]*</horizontal_fov>",
            f"<horizontal_fov>{eff_hfov_deg:.2f}</horizontal_fov>",
            gui_text,
            count=1,
        )
    elif "<camera_pose>" in gui_text:
        gui_text = re.sub(
            r"(<camera_pose>[^<]*</camera_pose>)",
            rf"\1\n  <horizontal_fov>{eff_hfov_deg:.2f}</horizontal_fov>",
            gui_text,
            count=1,
        )
if include_settings_panel == "1" and 'filename="RemoteRenderSettings"' not in gui_text:
    settings_plugin = (
        '\n<!-- Remote renderer quality & feature settings -->\n'
        '<plugin filename="RemoteRenderSettings" name="Remote Render Settings">\n'
        '  <gz-gui>\n'
        '    <title>Remote Render Settings</title>\n'
        '    <property type="bool" key="showTitleBar">true</property>\n'
        '    <property type="string" key="state">docked</property>\n'
        '  </gz-gui>\n'
        '</plugin>\n\n'
    )
    if 'filename="ComponentInspector"' in gui_text:
        gui_text = re.sub(
            r'(<plugin\b[^>]*filename="ComponentInspector")',
            settings_plugin + r"\1",
            gui_text,
            count=1,
        )
    else:
        gui_text += settings_plugin
open(dst_gui, "w", encoding="utf-8").write(gui_text)

meta_lines = [
    f"HAS_SENSORS_PLUGIN={'1' if has_sensors_plugin else '0'}",
]
if ext_env_map and has_cli_env_map != "1":
    meta_lines.append(f"SDF_ENV_MAP={shlex.quote(ext_env_map)}")
if ext_env_intensity and has_cli_ibl_intensity != "1":
    meta_lines.append(f"SDF_IBL_INTENSITY={shlex.quote(ext_env_intensity)}")
open(dst_meta, "w", encoding="utf-8").write("\n".join(meta_lines) + "\n")
PY

  if [[ -f "${TMP_META}" ]]; then
    # shellcheck disable=SC1090
    source "${TMP_META}"
    if [[ -z "${ENV_MAP}" && -n "${SDF_ENV_MAP:-}" ]]; then
      ENV_MAP="${SDF_ENV_MAP}"
    fi
    if [[ -z "${IBL_INTENSITY}" && -n "${SDF_IBL_INTENSITY:-}" ]]; then
      IBL_INTENSITY="${SDF_IBL_INTENSITY}"
    fi
  fi

  if [[ "${GUI_MODE}" == "external" && "${HAS_SENSORS_PLUGIN}" == "0" ]]; then
    echo "Error: --gui-mode external requires a world with gz-sim-sensors-system so gz sim -s loads the embedded renderer and binds ${EXTERNAL_ENDPOINT}." >&2
    echo "For sensorless worlds like $(basename "${WORLD_ABS}"), use --gui-mode local (runs embedded ${BACKEND} directly inside the GUI process)." >&2
    exit 1
  fi

  if [[ "${GUI_MODE}" == "local" && "${HAS_SENSORS_PLUGIN}" == "1" && -z "${EXTERNAL_ENDPOINT}" ]]; then
    EXTERNAL_ENDPOINT="${DEFAULT_EXT_EP}"
  fi

  WORLD_TO_RUN="${TMP_WORLD}"
  GUI_ARGS=(--gui-config "${TMP_GUI}")
fi

# Export embedded & Wire v2 env vars (NEVER export GZ_RENDERING_REMOTE_ROLE globally!)
unset GZ_RENDERING_REMOTE_ROLE || true
unset GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS || true

export GZ_RENDERING_REMOTE_SESSION="${SESSION}"
export GZ_RENDERING_REMOTE_ENDPOINT="${INPROC_ENDPOINT}"
export GZ_RENDERING_REMOTE_TRANSPORT="shm"

export GZ_RENDERING_EMBEDDED_BACKEND="${BACKEND}"
if [[ -n "${BACKEND_LIB}" ]]; then
  export GZ_RENDERING_EMBEDDED_BACKEND_LIB="${BACKEND_LIB}"
fi
if [[ -n "${PRIMARY_QUALITY}" ]]; then
  export GZ_RENDERING_EMBEDDED_QUALITY="${PRIMARY_QUALITY}"
fi
export GZ_RENDERING_EMBEDDED_SENSOR_WORKERS="${SENSOR_WORKERS}"
if [[ -n "${SENSOR_QUALITY}" ]]; then
  export GZ_RENDERING_EMBEDDED_SENSOR_QUALITY="${SENSOR_QUALITY}"
fi
if [[ -n "${EXTERNAL_ENDPOINT}" ]]; then
  export GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT="${EXTERNAL_ENDPOINT}"
else
  unset GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT || true
fi
if [[ -n "${ENV_MAP}" ]]; then
  export GZ_RENDERING_EMBEDDED_ENV_MAP="${ENV_MAP}"
fi
if [[ -n "${IBL_INTENSITY}" ]]; then
  export GZ_RENDERING_EMBEDDED_IBL_INTENSITY="${IBL_INTENSITY}"
fi
if [[ -n "${EXPOSURE_EV}" ]]; then
  export GZ_RENDERING_EMBEDDED_EXPOSURE_EV="${EXPOSURE_EV}"
fi
if [[ -n "${GI_MODE}" ]]; then
  export GZ_RENDERING_EMBEDDED_GI="${GI_MODE}"
fi
if [[ -n "${BLOOM_MODE}" ]]; then
  export GZ_RENDERING_EMBEDDED_BLOOM="${BLOOM_MODE}"
fi
if [[ -n "${TONEMAP_LUT}" ]]; then
  export GZ_RENDERING_EMBEDDED_TONEMAP_LUT="${TONEMAP_LUT}"
fi
if [[ "${NO_DEFAULT_IBL}" == "1" ]]; then
  export GZ_RENDERING_EMBEDDED_NO_DEFAULT_IBL="1"
fi
if [[ "${VERBOSE}" == "1" ]]; then
  export GZ_RENDERING_EMBEDDED_VERBOSE="1"
fi

if [[ "${DRY_RUN}" == "1" ]]; then
  echo "# Mode: embedded-${BACKEND} | GUI mode: ${GUI_MODE}"
  env | grep -E '^(GZ_IP|GZ_RENDERING_REMOTE_[^=]*|GZ_RENDERING_EMBEDDED_[^=]*)=' | sort
  if [[ "${GUI_MODE}" == "local" ]]; then
    echo "gz sim --render-engine remote ${GUI_ARGS[*]+"${GUI_ARGS[*]}"} ${WORLD_TO_RUN} ${GZ_SIM_ARGS[*]+"${GZ_SIM_ARGS[*]}"}"
  elif [[ "${GUI_MODE}" == "none" ]]; then
    if [[ "${HAS_SERVER_ONLY_FLAG}" == "1" ]]; then
      echo "gz sim --render-engine remote ${WORLD_TO_RUN} ${GZ_SIM_ARGS[*]+"${GZ_SIM_ARGS[*]}"}"
    else
      echo "gz sim -s --render-engine remote ${WORLD_TO_RUN} ${GZ_SIM_ARGS[*]+"${GZ_SIM_ARGS[*]}"}"
    fi
  else
    echo "# Background server:"
    echo "gz sim -s --render-engine remote ${WORLD_TO_RUN} ${GZ_SIM_ARGS[*]+"${GZ_SIM_ARGS[*]}"} &"
    echo "# Foreground external GUI (embedded env unset):"
    echo "env -u GZ_RENDERING_EMBEDDED_BACKEND -u GZ_RENDERING_EMBEDDED_BACKEND_LIB -u GZ_RENDERING_EMBEDDED_SENSOR_WORKERS -u GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT GZ_RENDERING_REMOTE_ENDPOINT=${EXTERNAL_ENDPOINT} gz sim -g ${GUI_ARGS[*]+"${GUI_ARGS[*]}"}"
  fi
  exit 0
fi

if [[ "${GUI_MODE}" == "none" ]]; then
  if [[ "${HAS_SERVER_ONLY_FLAG}" == "1" ]]; then
    gz sim --render-engine remote "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
  else
    gz sim -s --render-engine remote "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
  fi
elif [[ "${GUI_MODE}" == "local" ]]; then
  gz sim --render-engine remote ${GUI_ARGS[@]+"${GUI_ARGS[@]}"} "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
else
  # --gui-mode external: start dual-homed server in background, then attach external gz sim -g
  if [[ "${HAS_SERVER_ONLY_FLAG}" == "1" ]]; then
    gz sim --render-engine remote "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"} &
  else
    gz sim -s --render-engine remote "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"} &
  fi
  SERVER_PID=$!

  # Wait briefly for external Zenoh TCP endpoint to bind before launching gz sim -g
  python3 - "${EXTERNAL_ENDPOINT}" "${SERVER_PID}" <<'PY'
import os, re, socket, sys, time

ep = sys.argv[1]
pid = int(sys.argv[2])
m = re.match(r"^(?:tcp/)?([^:]+):(\d+)$", ep)
host, port = (m.group(1), int(m.group(2))) if m else ("127.0.0.1", 17447)
deadline = time.monotonic() + 8.0
while time.monotonic() < deadline:
    try:
        os.kill(pid, 0)
    except OSError:
        sys.exit(1)
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.1)
    try:
        s.connect((host, port))
        s.close()
        sys.exit(0)
    except OSError:
        s.close()
        time.sleep(0.1)
sys.exit(0)
PY

  if ! kill -0 "${SERVER_PID}" 2>/dev/null; then
    echo "Error: gz sim -s (embedded-${BACKEND}) exited unexpectedly." >&2
    exit 1
  fi

  (
    unset GZ_RENDERING_EMBEDDED_BACKEND \
          GZ_RENDERING_EMBEDDED_BACKEND_LIB \
          GZ_RENDERING_EMBEDDED_SENSOR_WORKERS \
          GZ_RENDERING_EMBEDDED_SENSOR_QUALITY \
          GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT \
          GZ_RENDERING_EMBEDDED_QUALITY \
          GZ_RENDERING_EMBEDDED_ENV_MAP \
          GZ_RENDERING_EMBEDDED_IBL_INTENSITY \
          GZ_RENDERING_EMBEDDED_EXPOSURE_EV \
          GZ_RENDERING_EMBEDDED_GI \
          GZ_RENDERING_EMBEDDED_BLOOM \
          GZ_RENDERING_EMBEDDED_TONEMAP_LUT
    export GZ_RENDERING_REMOTE_ENDPOINT="${EXTERNAL_ENDPOINT}"
    export GZ_RENDERING_REMOTE_SESSION="${SESSION}"
    export GZ_RENDERING_REMOTE_TRANSPORT="shm"
    gz sim -g ${GUI_ARGS[@]+"${GUI_ARGS[@]}"}
  )
fi
