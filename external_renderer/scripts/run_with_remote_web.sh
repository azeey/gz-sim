#!/usr/bin/env bash
set -euo pipefail

# Launch any Gazebo SDF world headless (`gz sim -s -r`) with the Wire Protocol v2
# `gz_remote_ws_bridge` (Zenoh v2 <-> Binary WebSocket GZR2 + Sandboxed HTTP /assets
# + COOP/COEP static hosting for external_renderer/web + Bevy 0.20 WebGPU Wasm).
#
# Compatible with Bash 3.2 (default macOS /bin/bash) and Bash 4/5 on Linux.
#
# Usage:
#   ./scripts/run_with_remote_web.sh [options...] <world.sdf> [extra gz sim args...]
#
# Options:
#   --port <port>               HTTP/WS bridge port (default: 8080)
#   --bind <host:port>          Full HTTP/WS listen address (default: 127.0.0.1:<port>)
#   --quality <tier>            low | medium | high | ultra (default: high)
#   --env-map <path|none|auto>  HDRI environment map path (default: auto-detected per scene)
#   --ibl-intensity <lux>       Initial IBL intensity in lux (default: 350)
#   --exposure-ev <ev>          Initial EV100 exposure (default: 9.7)
#   --session <name>            Wire v2 session name (default: default)
#   --endpoint <tcp/...>        Zenoh v2 endpoint (default: tcp/127.0.0.1:17447)
#   --web-dir <dir>             Static web root (default: external_renderer/web; alias: --gzweb-dir, --static-dir)
#   --pkg-dir <dir>             Bevy Wasm pkg directory (default: bevy_renderer/pkg)
#   --asset-root <dir>          Extra allowed HTTP asset root (repeatable)
#   --gz-ws-port <port>         Also inject gz-sim-websocket-server-system on <port>
#   --no-build                  Do not auto-build gz_remote_ws_bridge if missing
#   --dry-run                   Print resolved bridge/gz commands and URL, then exit
#   --verbose                   Verbose bridge logging
#   -h, --help                  Show this help

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${EXT_DIR}/../../.." && pwd)"
BRIDGE_MANIFEST="${EXT_DIR}/ws_bridge/Cargo.toml"
BRIDGE_BIN="${EXT_DIR}/ws_bridge/target/release/gz_remote_ws_bridge"

PORT="${GZ_REMOTE_WEB_PORT:-8080}"
BIND_ADDR=""
QUALITY="${GZ_REMOTE_WEB_QUALITY:-high}"
ENV_MAP=""
HAS_CLI_ENV_MAP=0
IBL_INTENSITY=""
HAS_CLI_IBL_INTENSITY=0
EXPOSURE_EV="9.7"
SESSION="${GZ_RENDERING_REMOTE_SESSION:-default}"
ZENOH_ENDPOINT="${GZ_RENDERING_REMOTE_ENDPOINT:-tcp/127.0.0.1:17447}"
GZWEB_DIR="${GZ_REMOTE_WEB_DIR:-${GZ_REMOTE_WEB_GZWEB_DIR:-${EXT_DIR}/web}}"
PKG_DIR="${GZ_REMOTE_WEB_PKG_DIR:-${EXT_DIR}/bevy_renderer/pkg}"
GZ_WS_PORT=""
NO_BUILD=0
DRY_RUN=0
VERBOSE=0
WORLD_IN=""
EXTRA_ASSET_ROOTS=()
GZ_SIM_ARGS=()

usage() {
  sed -n '10,32p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --port)
      if [[ $# -lt 2 ]]; then echo "Error: --port requires an argument" >&2; exit 1; fi
      PORT="$2"
      shift 2
      ;;
    --bind)
      if [[ $# -lt 2 ]]; then echo "Error: --bind requires an argument" >&2; exit 1; fi
      BIND_ADDR="$2"
      shift 2
      ;;
    --quality|--quality-preset|--preset)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      QUALITY="$2"
      shift 2
      ;;
    --env-map|--ibl-hdr)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      ENV_MAP="$2"
      HAS_CLI_ENV_MAP=1
      shift 2
      ;;
    --ibl-intensity)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      IBL_INTENSITY="$2"
      HAS_CLI_IBL_INTENSITY=1
      shift 2
      ;;
    --exposure-ev)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      EXPOSURE_EV="$2"
      shift 2
      ;;
    --session)
      if [[ $# -lt 2 ]]; then echo "Error: --session requires an argument" >&2; exit 1; fi
      SESSION="$2"
      shift 2
      ;;
    --endpoint|--zenoh-endpoint)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      ZENOH_ENDPOINT="$2"
      shift 2
      ;;
    --web-dir|--gzweb-dir|--static-dir)
      if [[ $# -lt 2 ]]; then echo "Error: $1 requires an argument" >&2; exit 1; fi
      GZWEB_DIR="$2"
      shift 2
      ;;
    --pkg-dir)
      if [[ $# -lt 2 ]]; then echo "Error: --pkg-dir requires an argument" >&2; exit 1; fi
      PKG_DIR="$2"
      shift 2
      ;;
    --asset-root)
      if [[ $# -lt 2 ]]; then echo "Error: --asset-root requires an argument" >&2; exit 1; fi
      EXTRA_ASSET_ROOTS+=("$2")
      shift 2
      ;;
    --gz-ws-port)
      if [[ $# -lt 2 ]]; then echo "Error: --gz-ws-port requires an argument" >&2; exit 1; fi
      GZ_WS_PORT="$2"
      shift 2
      ;;
    --no-build)
      NO_BUILD=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --verbose)
      VERBOSE=1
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
  usage >&2
  exit 1
fi

if [[ -z "${BIND_ADDR}" ]]; then
  BIND_ADDR="127.0.0.1:${PORT}"
fi

export GZ_IP=127.0.0.1
export GZ_RENDERING_REMOTE_SESSION="${SESSION}"
export GZ_RENDERING_REMOTE_ENDPOINT="${ZENOH_ENDPOINT}"

if [[ -f "${WS_ROOT}/install/setup.sh" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "${WS_ROOT}/install/setup.sh"
  set -u
fi
export PATH="${HOME}/.cargo/bin:${WS_ROOT}/.pixi/envs/default/bin:${WS_ROOT}/install/bin:/opt/homebrew/bin:${HOME}/.local/bin:${PATH}"

# Resolve world path cleanly (relative, example worlds, or showcase scenes)
WORLD_PATH="${WORLD_IN}"
if [[ ! -f "${WORLD_PATH}" && -f "${WS_ROOT}/src/gz-sim/examples/worlds/${WORLD_IN}" ]]; then
  WORLD_PATH="${WS_ROOT}/src/gz-sim/examples/worlds/${WORLD_IN}"
elif [[ ! -f "${WORLD_PATH}" && -f "${EXT_DIR}/examples/gltf_showcase/scenes/${WORLD_IN}" ]]; then
  WORLD_PATH="${EXT_DIR}/examples/gltf_showcase/scenes/${WORLD_IN}"
elif [[ ! -f "${WORLD_PATH}" && -f "${EXT_DIR}/examples/robotics_render_comparison/scenes/${WORLD_IN}" ]]; then
  WORLD_PATH="${EXT_DIR}/examples/robotics_render_comparison/scenes/${WORLD_IN}"
fi

if [[ ! -f "${WORLD_PATH}" ]]; then
  echo "Error: world SDF not found: ${WORLD_IN}" >&2
  exit 1
fi

WORLD_ABS="$(python3 -c 'import os,sys; print(os.path.abspath(sys.argv[1]))' "${WORLD_PATH}")"
WORLD_DIR="$(dirname "${WORLD_ABS}")"

# Populate GZ_SIM_RESOURCE_PATH BEFORE starting bridge & gz sim so model:// and
# relative asset paths resolve identically in Gazebo and the HTTP /assets server.
EXTRA_RES="${WORLD_DIR}:${WORLD_DIR}/models"
[[ -d "${WORLD_DIR}/assets" ]] && EXTRA_RES="${WORLD_DIR}/assets:${EXTRA_RES}"
if [[ -d "${WORLD_DIR}/../assets" || -d "${WORLD_DIR}/../models" ]]; then
  WORLD_PARENT="$(cd "${WORLD_DIR}/.." && pwd)"
  EXTRA_RES="${EXTRA_RES}:${WORLD_PARENT}"
fi
[[ -d "${WORLD_DIR}/upgraded_models" ]] && EXTRA_RES="${WORLD_DIR}/upgraded_models:${EXTRA_RES}"

for d in \
  "${EXT_DIR}/warehouse_case_study/study/upgraded_models" \
  "${EXT_DIR}/warehouse_case_study/study" \
  "${EXT_DIR}/examples/robotics_render_comparison" \
  "${EXT_DIR}/examples/gltf_showcase"; do
  if [[ -d "${d}" ]]; then
    EXTRA_RES="${EXTRA_RES}:${d}"
  fi
done
export GZ_SIM_RESOURCE_PATH="${EXTRA_RES}:${GZ_SIM_RESOURCE_PATH:-}"

TMP_WORLD="/tmp/gz_remote_web_world_$$.sdf"
TMP_META="/tmp/gz_remote_web_meta_$$.env"
BRIDGE_PID=""
GZ_PID=""

cleanup() {
  if [[ -n "${GZ_PID}" ]] && kill -0 "${GZ_PID}" 2>/dev/null; then
    kill "${GZ_PID}" 2>/dev/null || true
    wait "${GZ_PID}" 2>/dev/null || true
  fi
  if [[ -n "${BRIDGE_PID}" ]] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    kill "${BRIDGE_PID}" 2>/dev/null || true
    wait "${BRIDGE_PID}" 2>/dev/null || true
  fi
  [[ -f "${TMP_WORLD}" ]] && rm -f "${TMP_WORLD}"
  [[ -f "${TMP_META}" ]] && rm -f "${TMP_META}"
}
trap cleanup EXIT INT TERM

# Patch SDF for headless remote rendering:
# - Strip legacy gz-sim-external-renderer-system and <gui>...</gui> blocks
# - Preserve default server.config plugins when a world (e.g. shapes.sdf) had none
# - Ensure gz-sim-sensors-system uses <render_engine>remote</render_engine>
# - Ensure gz-sim-apply-link-wrench-system is loaded for browser MouseDrag
# - Optionally inject gz-sim-websocket-server-system when --gz-ws-port is set
python3 - "${WORLD_ABS}" "${TMP_WORLD}" "${TMP_META}" "${EXT_DIR}" \
  "${HAS_CLI_ENV_MAP}" "${ENV_MAP}" "${HAS_CLI_IBL_INTENSITY}" "${IBL_INTENSITY}" \
  "${GZ_WS_PORT}" <<'PY'
import json, os, re, shlex, sys

(
    src_sdf, dst_sdf, dst_meta, ext_dir,
    has_cli_env_map, cli_env_map, has_cli_ibl, cli_ibl,
    gz_ws_port,
) = sys.argv[1:10]

world_dir = os.path.dirname(os.path.abspath(src_sdf))
world_file = os.path.basename(src_sdf)
text = open(src_sdf, "r", encoding="utf-8").read()

# 1. Extract world name
m_world = re.search(r'<world\b[^>]*name=["\']([^"\']+)["\']', text)
world_name = m_world.group(1) if m_world else "default"

# 2. Extract metadata from legacy ExternalRendererSystem plugin if present, then strip it
ext_env_map = ""
ext_ibl = ""
ext_cam_pose = ""
ext_re = re.compile(
    r"<plugin\b[^>]*gz-sim-external-renderer-system[^>]*>(.*?)</plugin>",
    flags=re.DOTALL,
)
for m in ext_re.finditer(text):
    blk = m.group(1)
    me = re.search(r"<environment_map>\s*([^<]+?)\s*</environment_map>", blk)
    if me and not ext_env_map:
        raw = me.group(1).strip()
        cand = raw if os.path.isabs(raw) else os.path.join(world_dir, raw)
        ext_env_map = os.path.abspath(cand) if os.path.isfile(cand) else raw
    mi = re.search(r"<environment_intensity>\s*([^<]+?)\s*</environment_intensity>", blk)
    if mi and not ext_ibl:
        ext_ibl = mi.group(1).strip()
    mc = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", blk)
    if mc and not ext_cam_pose:
        ext_cam_pose = mc.group(1).strip()
text = ext_re.sub("", text)

# 3. Extract GUI camera_pose before stripping <gui>...</gui>
gui_cam_pose = ""
m_gui_cp = re.search(r"<camera_pose>\s*([^<]+?)\s*</camera_pose>", text)
if m_gui_cp:
    gui_cam_pose = m_gui_cp.group(1).strip()
text = re.sub(r"<gui\b[^>]*>.*?</gui>", "", text, flags=re.DOTALL)

# 4. Detect whether <world> originally declared any <plugin> elements.
#    If not (e.g. shapes.sdf), inject Gazebo's default server.config plugins so
#    adding Sensors + ApplyLinkWrench does not disable Physics / SceneBroadcaster!
had_any_plugin = bool(re.search(r"<plugin\b", text))

# 5. Patch or inject gz-sim-sensors-system with <render_engine>remote</render_engine>
has_sensors = bool(re.search(r"<plugin\b[^>]*gz-sim-sensors-system", text))
if has_sensors:
    def patch_sensors(match):
        blk = match.group(0)
        if "<render_engine>" in blk:
            return re.sub(
                r"<render_engine>[^<]*</render_engine>",
                "<render_engine>remote</render_engine>",
                blk,
            )
        return blk.replace(
            "</plugin>",
            "  <render_engine>remote</render_engine>\n    </plugin>",
            1,
        )
    text = re.sub(
        r"<plugin\b[^>]*gz-sim-sensors-system[^>]*>.*?</plugin>",
        patch_sensors,
        text,
        flags=re.DOTALL,
    )

injected_plugins = []
if not had_any_plugin:
    injected_plugins.append(
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
    )
    injected_plugins.append(
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>'
    )
    injected_plugins.append(
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>'
    )
if not has_sensors:
    injected_plugins.append(
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
        '      <render_engine>remote</render_engine>\n'
        '    </plugin>'
    )
if "gz-sim-apply-link-wrench-system" not in text:
    injected_plugins.append(
        '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench">\n'
        '      <verbose>false</verbose>\n'
        '    </plugin>'
    )
if gz_ws_port and "gz-sim-websocket-server-system" not in text:
    injected_plugins.append(
        '    <plugin filename="gz-sim-websocket-server-system" name="gz::sim::systems::WebsocketServer">\n'
        '      <publication_hz>30</publication_hz>\n'
        f'      <port>{gz_ws_port}</port>\n'
        '      <max_connections>-1</max_connections>\n'
        '    </plugin>'
    )

if injected_plugins:
    block = "\n" + "\n".join(injected_plugins) + "\n  </world>"
    text = re.sub(r"</world>", block, text, count=1)

open(dst_sdf, "w", encoding="utf-8").write(text)

# 6. Auto-detect HDRI, IBL intensity, and camera_pose from showcase scenes.json
auto_env_map = ""
auto_ibl = ""
auto_cam = ""
for scenes_json in (
    os.path.join(ext_dir, "examples/gltf_showcase/scenes/scenes.json"),
    os.path.join(ext_dir, "examples/robotics_render_comparison/scenes/scenes.json"),
):
    if not os.path.isfile(scenes_json):
        continue
    try:
        data = json.load(open(scenes_json, "r", encoding="utf-8"))
        base = os.path.dirname(os.path.dirname(scenes_json))
        entries = data if isinstance(data, list) else data.get("scenes", [])
        for sc in entries:
            sdf_ref = sc.get("sdf", "")
            if os.path.basename(sdf_ref) == world_file or sc.get("id") == world_name:
                hdr_rel = sc.get("hdr", "")
                if hdr_rel:
                    cand = hdr_rel if os.path.isabs(hdr_rel) else os.path.normpath(os.path.join(base, hdr_rel))
                    if os.path.isfile(cand):
                        auto_env_map = cand
                if sc.get("bevy_env_intensity") is not None:
                    auto_ibl = str(sc["bevy_env_intensity"])
                cp = sc.get("camera_pose", "")
                if isinstance(cp, (list, tuple)):
                    auto_cam = " ".join(str(x) for x in cp)
                elif isinstance(cp, str) and cp.strip():
                    auto_cam = cp.strip()
                break
    except Exception:
        pass
    if auto_env_map or auto_cam:
        break

if not auto_env_map and "gltf_showcase" in src_sdf:
    cand = os.path.join(
        ext_dir, "examples/robotics_render_comparison/assets/hdris/brown_photostudio_02_2k.hdr"
    )
    if os.path.isfile(cand):
        auto_env_map = cand

eff_env_map = cli_env_map if has_cli_env_map == "1" else (ext_env_map or auto_env_map)
if eff_env_map and eff_env_map not in ("none", "auto") and not os.path.isabs(eff_env_map):
    cand = os.path.join(world_dir, eff_env_map)
    if os.path.isfile(cand):
        eff_env_map = os.path.abspath(cand)
eff_ibl = cli_ibl if has_cli_ibl == "1" else (ext_ibl or auto_ibl or "350")
eff_cam = gui_cam_pose or ext_cam_pose or auto_cam

with open(dst_meta, "w", encoding="utf-8") as mf:
    mf.write(f"WORLD_NAME={shlex.quote(world_name)}\n")
    mf.write(f"EFF_ENV_MAP={shlex.quote(eff_env_map)}\n")
    mf.write(f"EFF_IBL_INTENSITY={shlex.quote(eff_ibl)}\n")
    mf.write(f"EFF_CAM_POSE={shlex.quote(eff_cam)}\n")
PY

# shellcheck disable=SC1090
source "${TMP_META}"

# Build gz_remote_ws_bridge automatically if missing (unless --no-build)
if [[ ! -x "${BRIDGE_BIN}" ]]; then
  if [[ "${NO_BUILD}" == "1" ]]; then
    echo "Error: ${BRIDGE_BIN} not found (and --no-build was specified). Build with:" >&2
    echo "  cargo build --release --manifest-path ${BRIDGE_MANIFEST}" >&2
    exit 1
  fi
  if [[ "${DRY_RUN}" == "0" ]]; then
    echo "[run_with_remote_web] Building gz_remote_ws_bridge (release)..." >&2
    cargo build --release --manifest-path "${BRIDGE_MANIFEST}"
  fi
fi

# Check web UI & Bevy Wasm pkg availability (warn clearly without aborting bridge-only runs)
BRIDGE_CMD=(
  "${BRIDGE_BIN}"
  --bind "${BIND_ADDR}"
  --zenoh-endpoint "${ZENOH_ENDPOINT}"
  --session "${SESSION}"
  --world "${WORLD_NAME}"
  --world-dir "${WORLD_DIR}"
  --quality "${QUALITY}"
  --exposure-ev "${EXPOSURE_EV}"
  --ibl-intensity "${EFF_IBL_INTENSITY}"
)
if [[ -d "${GZWEB_DIR}" ]]; then
  BRIDGE_CMD+=(--static-dir "${GZWEB_DIR}")
  if [[ ! -f "${GZWEB_DIR}/demo/bevy_remote.html" ]]; then
    echo "[run_with_remote_web] Note: ${GZWEB_DIR}/demo/bevy_remote.html not found yet." >&2
  fi
else
  echo "[run_with_remote_web] Warning: web UI dir not found at ${GZWEB_DIR} (pass --web-dir to serve UI)." >&2
fi
if [[ -d "${PKG_DIR}" ]]; then
  BRIDGE_CMD+=(--pkg-dir "${PKG_DIR}")
  if [[ ! -f "${PKG_DIR}/gz_bevy_renderer.js" ]]; then
    echo "[run_with_remote_web] Note: ${PKG_DIR}/gz_bevy_renderer.js not built yet (run wasm-pack in bevy_renderer/)." >&2
  fi
else
  echo "[run_with_remote_web] Warning: Bevy Wasm pkg dir not found at ${PKG_DIR} (pass --pkg-dir once built)." >&2
fi
if [[ -d "${WS_ROOT}/install/share/gz" ]]; then
  BRIDGE_CMD+=(--asset-root "${WS_ROOT}/install/share/gz")
fi
if [[ -n "${GZ_WS_PORT}" ]]; then
  BRIDGE_CMD+=(--gz-ws-port "${GZ_WS_PORT}")
fi
if [[ ${#EXTRA_ASSET_ROOTS[@]} -gt 0 ]]; then
  for r in "${EXTRA_ASSET_ROOTS[@]}"; do
    BRIDGE_CMD+=(--asset-root "${r}")
  done
fi
if [[ "${VERBOSE}" == "1" ]]; then
  BRIDGE_CMD+=(--verbose)
fi

GZ_CMD=(gz sim -s -r "${TMP_WORLD}")
if [[ ${#GZ_SIM_ARGS[@]} -gt 0 ]]; then
  for a in "${GZ_SIM_ARGS[@]}"; do
    GZ_CMD+=("${a}")
  done
fi

build_live_url() {
  local env_param="$1"
  python3 - "${BIND_ADDR}" "${SESSION}" "${QUALITY}" "${WORLD_NAME}" "${env_param}" "${GZ_WS_PORT}" "${EFF_CAM_POSE}" "${EFF_IBL_INTENSITY}" "${EXPOSURE_EV}" <<'PY'
import sys, urllib.parse

bind_addr, session, quality, world, env_val, gz_ws_port, cam_pose, ibl_lux, ev100 = sys.argv[1:10]
host_port = bind_addr
if host_port.startswith("0.0.0.0:"):
    host_port = "127.0.0.1:" + host_port.split(":", 1)[1]

params = [
    ("ws", f"ws://{host_port}/ws/render/v2/{session}"),
    ("assets", f"http://{host_port}"),
    ("pkg", "/pkg"),
    ("session", session),
    ("world", world),
    ("quality", quality),
]
if env_val:
    params.append(("env", env_val))
if ibl_lux:
    params.append(("ibl", ibl_lux))
if ev100:
    params.append(("ev", ev100))
if gz_ws_port:
    params.append(("gzws", f"ws://127.0.0.1:{gz_ws_port}"))
if cam_pose:
    params.append(("cam", cam_pose))

print(f"http://{host_port}/demo/bevy_remote.html?" + urllib.parse.urlencode(params))
PY
}

if [[ "${DRY_RUN}" == "1" ]]; then
  ENV_URL_PARAM=""
  if [[ -n "${EFF_ENV_MAP}" && "${EFF_ENV_MAP}" != "none" && "${EFF_ENV_MAP}" != "auto" ]]; then
    ENV_URL_PARAM="/assets/resolve?uri=$(python3 -c 'import sys,urllib.parse; print(urllib.parse.quote(sys.argv[1], safe=""))' "${EFF_ENV_MAP}")"
  elif [[ -n "${EFF_ENV_MAP}" ]]; then
    ENV_URL_PARAM="${EFF_ENV_MAP}"
  fi
  echo "BRIDGE_CMD: ${BRIDGE_CMD[*]}"
  echo "GZ_CMD: ${GZ_CMD[*]}"
  echo "LIVE_URL: $(build_live_url "${ENV_URL_PARAM}")"
  exit 0
fi

# Start gz_remote_ws_bridge first so Zenoh v2 Queryables are listening before gz sim boots
"${BRIDGE_CMD[@]}" &
BRIDGE_PID=$!

# Wait for HTTP/WS bridge readiness (up to 10s)
BRIDGE_READY=0
WAIT_HOST="${BIND_ADDR}"
if [[ "${WAIT_HOST}" == 0.0.0.0:* ]]; then
  WAIT_HOST="127.0.0.1:${WAIT_HOST#0.0.0.0:}"
fi
i=0
while [[ "${i}" -lt 50 ]]; do
  if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    echo "Error: gz_remote_ws_bridge exited unexpectedly during startup." >&2
    exit 1
  fi
  if curl -fsS "http://${WAIT_HOST}/api/info" >/dev/null 2>&1; then
    BRIDGE_READY=1
    break
  fi
  sleep 0.2
  i=$((i + 1))
done
if [[ "${BRIDGE_READY}" != "1" ]]; then
  echo "Error: gz_remote_ws_bridge did not become ready on http://${WAIT_HOST}/api/info" >&2
  exit 1
fi

# Resolve --env-map to its canonical /assets/r/<idx>/<rel_path> URL if available
RESOLVED_ENV_PARAM=""
if [[ -n "${EFF_ENV_MAP}" && "${EFF_ENV_MAP}" != "none" && "${EFF_ENV_MAP}" != "auto" ]]; then
  ENC_ENV="$(python3 -c 'import sys,urllib.parse; print(urllib.parse.quote(sys.argv[1], safe=""))' "${EFF_ENV_MAP}")"
  RESOLVED_ENV_PARAM="$(curl -fsS "http://${WAIT_HOST}/assets/resolve?uri=${ENC_ENV}&mode=json" 2>/dev/null \
    | python3 -c 'import json,sys; print(json.load(sys.stdin).get("url",""))' 2>/dev/null || true)"
  if [[ -z "${RESOLVED_ENV_PARAM}" ]]; then
    RESOLVED_ENV_PARAM="/assets/resolve?uri=${ENC_ENV}"
  fi
elif [[ -n "${EFF_ENV_MAP}" ]]; then
  RESOLVED_ENV_PARAM="${EFF_ENV_MAP}"
fi

LIVE_URL="$(build_live_url "${RESOLVED_ENV_PARAM}")"
echo ""
echo "========================================================================"
echo "  Gazebo Remote Web Renderer (Wire Protocol v2 + Bevy WebGPU Wasm)"
echo "  World   : ${WORLD_NAME} (${WORLD_ABS})"
echo "  Session : ${SESSION}  |  Quality: ${QUALITY}  |  Zenoh: ${ZENOH_ENDPOINT}"
echo "  Open URL: ${LIVE_URL}"
echo "========================================================================"
echo ""

# Launch gz sim -s -r in foreground-monitored child so Ctrl+C cleans up both
"${GZ_CMD[@]}" &
GZ_PID=$!
wait "${GZ_PID}"
