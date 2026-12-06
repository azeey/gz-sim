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
#   --preset <ssao|strict|default|low|medium|high|ultra>
#   --env-map <path.hdr|none|auto>
#   --ibl-intensity <lux>
#   --no-default-ibl
#   --gi <on|off>
#   --bloom <on|off>
#   --exposure-ev <ev100>
#   --tonemap-lut <path.cube>
#   --sun-angular-diameter <deg>
#   --sun-shadow-samples <N>
#   --rect-light <x,y,z,roll,pitch,yaw,w,h,r,g,b,intensity,range>
#   --camera-pose "<x y z roll pitch yaw>"
#   --hfov <rad_or_deg>
#   --target-fps <fps>
#   --width <px>  --height <px>
#   --session <name>  --endpoint <tcp/...>
#   --sensor-workers <N>            # Spawn N dedicated headless sensor workers on consecutive ports
#   --sensor-quality <low|medium|high|ultra>  # Quality tier for dedicated sensor workers (hybrid GUI+sensors)
#   --no-settings-panel             # Do not dock the RemoteRenderSettings GUI panel
#   --verbose
#
# Environment overrides:
#   GZ_RENDERING_REMOTE_SESSION=default
#   GZ_RENDERING_REMOTE_ENDPOINT=tcp/127.0.0.1:17447
#   GZ_RENDERING_REMOTE_SENSOR_WORKERS=0
#   GZ_RENDERING_REMOTE_SENSOR_QUALITY=""
#   GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS=""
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
# Do NOT export GZ_RENDERING_REMOTE_ROLE into gz sim's shared environment:
# gz-sim-sensors-system reads GZ_RENDERING_REMOTE_ROLE before defaulting to
# "authoritative", so exporting "auto" causes Sensors to connect as standalone
# and breaks overlay_client deduplication. Pass it ONLY into MinimalScene XML!
REMOTE_GUI_ROLE="${GZ_RENDERING_REMOTE_ROLE:-auto}"
export GZ_RENDERING_REMOTE_TRANSPORT="${GZ_RENDERING_REMOTE_TRANSPORT:-shm}"

BEVY_EXTRA_ARGS=()
SENSOR_BEVY_ARGS=()
GZ_SIM_ARGS=()
WORLD_IN=""
HAS_CLI_ENV_MAP=0
HAS_CLI_IBL_INTENSITY=0
CLI_CAM_POSE=""
CLI_HFOV=""
PRIMARY_QUALITY=""
SENSOR_WORKERS="${GZ_RENDERING_REMOTE_SENSOR_WORKERS:-0}"
SENSOR_QUALITY="${GZ_RENDERING_REMOTE_SENSOR_QUALITY:-}"
INCLUDE_SETTINGS_PANEL=1
if [[ "${GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL:-0}" == "1" ]]; then
  INCLUDE_SETTINGS_PANEL=0
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --env-map|--ibl-hdr)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      HAS_CLI_ENV_MAP=1
      BEVY_EXTRA_ARGS+=("$1" "$2")
      SENSOR_BEVY_ARGS+=("$1" "$2")
      shift 2
      ;;
    --ibl-intensity)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      HAS_CLI_IBL_INTENSITY=1
      BEVY_EXTRA_ARGS+=("$1" "$2")
      SENSOR_BEVY_ARGS+=("$1" "$2")
      shift 2
      ;;
    --camera-pose)
      if [[ $# -lt 2 ]]; then
        echo "Error: --camera-pose requires an argument" >&2
        exit 1
      fi
      # Accept either 1 quoted "x y z r p y" string or 6 separate numeric args
      if [[ "$2" == *" "* || "$2" == *","* ]]; then
        CLI_CAM_POSE="$2"
        BEVY_EXTRA_ARGS+=("--camera-pose" "$2")
        shift 2
      elif [[ $# -ge 7 ]]; then
        CLI_CAM_POSE="$2 $3 $4 $5 $6 $7"
        BEVY_EXTRA_ARGS+=("--camera-pose" "$2" "$3" "$4" "$5" "$6" "$7")
        shift 7
      else
        echo "Error: --camera-pose expects \"x y z r p y\" or 6 floats" >&2
        exit 1
      fi
      ;;
    --hfov|--camera-hfov)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      CLI_HFOV="$2"
      BEVY_EXTRA_ARGS+=("--camera-hfov" "$2")
      shift 2
      ;;
    --quality|--quality-preset|--preset)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      PRIMARY_QUALITY="$2"
      BEVY_EXTRA_ARGS+=("$1" "$2")
      shift 2
      ;;
    --sensor-workers)
      if [[ $# -lt 2 ]]; then
        echo "Error: --sensor-workers requires an integer argument" >&2
        exit 1
      fi
      SENSOR_WORKERS="$2"
      shift 2
      ;;
    --sensor-quality)
      if [[ $# -lt 2 ]]; then
        echo "Error: --sensor-quality requires a quality tier (low|medium|high|ultra)" >&2
        exit 1
      fi
      SENSOR_QUALITY="$2"
      shift 2
      ;;
    --exposure-ev|--tonemap-lut|--rect-light|--client-timeout)
      if [[ $# -lt 2 ]]; then
        echo "Error: $1 requires an argument" >&2
        exit 1
      fi
      BEVY_EXTRA_ARGS+=("$1" "$2")
      SENSOR_BEVY_ARGS+=("$1" "$2")
      shift 2
      ;;
    --gi|--bloom|--sun-angular-diameter|--sun-shadow-samples|--target-fps|--fps|--width|--height|--screenshot|--screenshot-after-frames|--max-frames)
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
    --no-default-ibl)
      HAS_CLI_ENV_MAP=1
      BEVY_EXTRA_ARGS+=("$1")
      SENSOR_BEVY_ARGS+=("$1")
      shift
      ;;
    --no-settings-panel)
      INCLUDE_SETTINGS_PANEL=0
      shift
      ;;
    --verbose)
      BEVY_EXTRA_ARGS+=("$1")
      SENSOR_BEVY_ARGS+=("$1")
      shift
      ;;
    --exit-after-screenshot|--enable-default-viewport|--default-viewport)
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
# and Bevy's URI-first asset loader resolve world-relative & model:// assets for
# Warehouse, Kitchen, Sponza, Workshop, warehouse_bevy.sdf, and glTF showcase.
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

TMP_WORLD=""
TMP_GUI=""
TMP_EXTRACTED=""
TMP_SENSOR_EXTRACTED=""
SERVER_PID=""
WORKER_PIDS=()

cleanup() {
  if [[ ${#WORKER_PIDS[@]} -gt 0 ]]; then
    for wpid in "${WORKER_PIDS[@]}"; do
      if [[ -n "${wpid}" ]] && kill -0 "${wpid}" 2>/dev/null; then
        kill "${wpid}" 2>/dev/null || true
      fi
    done
    for wpid in "${WORKER_PIDS[@]}"; do
      [[ -n "${wpid}" ]] && wait "${wpid}" 2>/dev/null || true
    done
  fi
  if [[ -n "${SERVER_PID}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill "${SERVER_PID}" 2>/dev/null || true
    wait "${SERVER_PID}" 2>/dev/null || true
  fi
  [[ -n "${TMP_WORLD}" && -f "${TMP_WORLD}" ]] && rm -f "${TMP_WORLD}"
  [[ -n "${TMP_GUI}" && -f "${TMP_GUI}" ]] && rm -f "${TMP_GUI}"
  [[ -n "${TMP_EXTRACTED}" && -f "${TMP_EXTRACTED}" ]] && rm -f "${TMP_EXTRACTED}"
  [[ -n "${TMP_SENSOR_EXTRACTED}" && -f "${TMP_SENSOR_EXTRACTED}" ]] && rm -f "${TMP_SENSOR_EXTRACTED}"
}
trap cleanup EXIT INT TERM

# Resolve multi-worker sensor endpoints (consecutive ports after primary endpoint)
if ! [[ "${SENSOR_WORKERS}" =~ ^[0-9]+$ ]]; then
  echo "Error: --sensor-workers must be a non-negative integer, got '${SENSOR_WORKERS}'" >&2
  exit 1
fi
SENSOR_WORKER_ENDPOINTS=()
SENSOR_ENDPOINTS_CSV="${GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS:-}"
if [[ "${SENSOR_WORKERS}" -gt 0 ]]; then
  if [[ -z "${SENSOR_QUALITY}" ]]; then
    SENSOR_QUALITY="${PRIMARY_QUALITY:-low}"
  fi
  if [[ "${GZ_RENDERING_REMOTE_ENDPOINT}" =~ ^(.*):([0-9]+)$ ]]; then
    EP_PREFIX="${BASH_REMATCH[1]}"
    EP_BASE_PORT="${BASH_REMATCH[2]}"
  else
    echo "Error: cannot derive worker ports from endpoint '${GZ_RENDERING_REMOTE_ENDPOINT}' (expected proto/host:port)" >&2
    exit 1
  fi
  SENSOR_ENDPOINTS_CSV=""
  idx=1
  while [[ "${idx}" -le "${SENSOR_WORKERS}" ]]; do
    wport=$((EP_BASE_PORT + idx))
    wep="${EP_PREFIX}:${wport}"
    SENSOR_WORKER_ENDPOINTS+=("${wep}")
    if [[ -n "${SENSOR_ENDPOINTS_CSV}" ]]; then
      SENSOR_ENDPOINTS_CSV="${SENSOR_ENDPOINTS_CSV},${wep}"
    else
      SENSOR_ENDPOINTS_CSV="${wep}"
    fi
    idx=$((idx + 1))
  done
  export GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS="${SENSOR_ENDPOINTS_CSV}"
fi

GUI_ARGS=()
WORLD_TO_RUN="${WORLD_PATH}"
SDF_EXTRACTED_ARGS=()
SDF_SENSOR_EXTRACTED_ARGS=()

# Patch SDF & GUI config BEFORE starting gz_bevy_renderer so any legacy
# ExternalRendererSystem metadata (<environment_map>, <environment_intensity>,
# <rect_light>, <camera_pose>, <camera_hfov>) is extracted as defaults!
if [[ -n "${WORLD_ABS}" ]]; then
  TMP_WORLD="/tmp/gz_remote_bevy_world_$$.sdf"
  TMP_GUI="/tmp/gz_remote_bevy_gui_$$.config"
  TMP_EXTRACTED="/tmp/gz_remote_bevy_args_$$.txt"
  TMP_SENSOR_EXTRACTED="/tmp/gz_remote_bevy_sensor_args_$$.txt"

  python3 - "${WORLD_ABS}" "${TMP_WORLD}" "${BASE_GUI_CFG}" "${TMP_GUI}" \
    "${TMP_EXTRACTED}" "${TMP_SENSOR_EXTRACTED}" \
    "${GZ_RENDERING_REMOTE_ENDPOINT}" "${GZ_RENDERING_REMOTE_SESSION}" \
    "${GZ_RENDERING_REMOTE_TRANSPORT}" "${REMOTE_GUI_ROLE}" \
    "${HAS_CLI_ENV_MAP}" "${HAS_CLI_IBL_INTENSITY}" \
    "${CLI_CAM_POSE}" "${CLI_HFOV}" "${INCLUDE_SETTINGS_PANEL}" \
    "${SENSOR_ENDPOINTS_CSV}" <<'PY'
import math, os, re, sys

(
    src_sdf, dst_sdf, src_gui, dst_gui, dst_args, dst_sensor_args,
    endpoint, session, transport, role,
    has_cli_env_map, has_cli_ibl_intensity,
    cli_cam_pose, cli_hfov, include_settings_panel,
    sensor_endpoints_csv,
) = sys.argv[1:17]

world_dir = os.path.dirname(os.path.abspath(src_sdf))
text = open(src_sdf, "r", encoding="utf-8").read()

# 1. Extract metadata from legacy ExternalRendererSystem plugin if present
#    (e.g. warehouse_case_study/study/warehouse_bevy.sdf), then strip the plugin!
ext_env_map = None
ext_env_intensity = None
ext_cam_pose = None
ext_cam_hfov = None
ext_rect_lights = []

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

    for rm in re.finditer(r"<(?:rect_light|area_light)\b[^>]*>(.*?)</(?:rect_light|area_light)>", blk, flags=re.DOTALL):
        rb = rm.group(1)
        pose_m = re.search(r"<pose>\s*([^<]+?)\s*</pose>", rb)
        size_m = re.search(r"<size>\s*([^<]+?)\s*</size>", rb)
        col_m = re.search(r"<color>\s*([^<]+?)\s*</color>", rb)
        int_m = re.search(r"<intensity>\s*([^<]+?)\s*</intensity>", rb)
        rng_m = re.search(r"<range>\s*([^<]+?)\s*</range>", rb)
        pose_vals = (pose_m.group(1).split() if pose_m else ["0", "0", "0", "0", "0", "0"])
        size_vals = (size_m.group(1).split() if size_m else ["1", "1"])
        col_vals = (col_m.group(1).split() if col_m else ["1", "1", "1"])
        inten = int_m.group(1).strip() if int_m else "1000"
        rng = rng_m.group(1).strip() if rng_m else "10"
        if len(pose_vals) >= 6 and len(size_vals) >= 2 and len(col_vals) >= 3:
            spec = ",".join(
                pose_vals[:6] + size_vals[:2] + col_vals[:3] + [inten, rng]
            )
            ext_rect_lights.append(spec)

text = ext_re.sub("", text)

# 2. Extract camera_pose / horizontal_fov from <gui><plugin filename="MinimalScene"> if present,
#    and detect whether the world's <scene> enables <sky> so pure-GUI sessions preserve HDRI Skybox.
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

# Switch any Sensors system render_engine to remote (and inject <sensor_endpoints> when configured)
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
    if sensor_endpoints_csv:
        if "<sensor_endpoints>" in blk:
            blk = re.sub(
                r"<sensor_endpoints>[^<]*</sensor_endpoints>",
                f"<sensor_endpoints>{sensor_endpoints_csv}</sensor_endpoints>",
                blk,
            )
        else:
            blk = blk.replace(
                "</plugin>",
                f"  <sensor_endpoints>{sensor_endpoints_csv}</sensor_endpoints>\n    </plugin>",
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

# Resolve effective camera pose & hfov (CLI > GUI MinimalScene > ExternalRendererSystem)
eff_cam_pose = cli_cam_pose.strip() or gui_cam_pose or ext_cam_pose
eff_hfov_raw = cli_hfov.strip() or gui_hfov or ext_cam_hfov
eff_hfov_deg = None
if eff_hfov_raw:
    try:
        v = float(eff_hfov_raw)
        # Values <= 3.15 are radians (SDF / scenes.json); convert to degrees for MinimalScene
        eff_hfov_deg = math.degrees(v) if v <= 3.15 else v
    except ValueError:
        eff_hfov_deg = None

gui_text = open(src_gui, "r", encoding="utf-8").read()
remote_tags = (
    "<engine>remote</engine>\n"
    f"  <remote_endpoint>{endpoint}</remote_endpoint>\n"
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

# Write extracted Bevy CLI defaults (one token per line for safe Bash 3.2 reading)
extracted_tokens = []
sensor_extracted_tokens = []
if ext_env_map and has_cli_env_map != "1":
    extracted_tokens += ["--env-map", ext_env_map]
    sensor_extracted_tokens += ["--env-map", ext_env_map]
if ext_env_intensity and has_cli_ibl_intensity != "1":
    extracted_tokens += ["--ibl-intensity", ext_env_intensity]
    sensor_extracted_tokens += ["--ibl-intensity", ext_env_intensity]
if eff_cam_pose and not cli_cam_pose.strip():
    extracted_tokens += ["--camera-pose", eff_cam_pose]
if eff_hfov_deg is not None and not cli_hfov.strip():
    extracted_tokens += ["--camera-hfov", f"{math.radians(eff_hfov_deg):.5f}"]
for rl in ext_rect_lights:
    extracted_tokens += ["--rect-light", rl]
    sensor_extracted_tokens += ["--rect-light", rl]
open(dst_args, "w", encoding="utf-8").write("\n".join(extracted_tokens) + ("\n" if extracted_tokens else ""))
open(dst_sensor_args, "w", encoding="utf-8").write("\n".join(sensor_extracted_tokens) + ("\n" if sensor_extracted_tokens else ""))
PY

  if [[ -f "${TMP_EXTRACTED}" ]]; then
    while IFS= read -r tok; do
      [[ -n "${tok}" ]] && SDF_EXTRACTED_ARGS+=("${tok}")
    done < "${TMP_EXTRACTED}"
  fi
  if [[ -f "${TMP_SENSOR_EXTRACTED}" ]]; then
    while IFS= read -r tok; do
      [[ -n "${tok}" ]] && SDF_SENSOR_EXTRACTED_ARGS+=("${tok}")
    done < "${TMP_SENSOR_EXTRACTED}"
  fi

  WORLD_TO_RUN="${TMP_WORLD}"
  GUI_ARGS=(--gui-config "${TMP_GUI}")
fi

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
    ${SDF_EXTRACTED_ARGS[@]+"${SDF_EXTRACTED_ARGS[@]}"} \
    ${BEVY_EXTRA_ARGS[@]+"${BEVY_EXTRA_ARGS[@]}"} \
    ${GZ_RENDERING_REMOTE_ARGS:-} &
  SERVER_PID=$!

  if [[ ${#SENSOR_WORKER_ENDPOINTS[@]} -gt 0 ]]; then
    SENSOR_GI_ARGS=()
    case "${SENSOR_QUALITY}" in
      low|Low|LOW|0|fast|medium|Medium|MEDIUM|1|med)
        SENSOR_GI_ARGS=(--gi off --bloom off)
        ;;
    esac
    for wep in "${SENSOR_WORKER_ENDPOINTS[@]}"; do
      # shellcheck disable=SC2086
      "${BEVY_BIN}" \
        --protocol v2 \
        --session "${GZ_RENDERING_REMOTE_SESSION}" \
        --endpoint "${wep}" \
        --quality "${SENSOR_QUALITY}" \
        ${SENSOR_GI_ARGS[@]+"${SENSOR_GI_ARGS[@]}"} \
        ${SDF_SENSOR_EXTRACTED_ARGS[@]+"${SDF_SENSOR_EXTRACTED_ARGS[@]}"} \
        ${SENSOR_BEVY_ARGS[@]+"${SENSOR_BEVY_ARGS[@]}"} &
      WORKER_PIDS+=("$!")
    done
  fi

  sleep 0.6
  if ! kill -0 "${SERVER_PID}" 2>/dev/null; then
    echo "Error: gz_bevy_renderer --protocol v2 exited unexpectedly." >&2
    exit 1
  fi
  if [[ ${#WORKER_PIDS[@]} -gt 0 ]]; then
    for wpid in "${WORKER_PIDS[@]}"; do
      if ! kill -0 "${wpid}" 2>/dev/null; then
        echo "Error: headless Bevy sensor worker (pid=${wpid}) exited unexpectedly." >&2
        exit 1
      fi
    done
  fi
fi

gz sim --render-engine remote ${GUI_ARGS[@]+"${GUI_ARGS[@]}"} "${WORLD_TO_RUN}" ${GZ_SIM_ARGS[@]+"${GZ_SIM_ARGS[@]}"}
