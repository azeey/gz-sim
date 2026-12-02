#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
UPG_MODELS="$STUDY/upgraded_models"
mkdir -p "$STUDY/logs" "$STUDY/renders"

capture_ev() {
  local EV="$1"
  local OUTD="$2"
  rm -rf "$STUDY/tmp_probe" "$OUTD"
  mkdir -p "$OUTD"
  local PIDS=()
  for fn in px nx py ny pz nz; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 4 -t "/probe_${fn}" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.6

  echo "=== Capturing warehouse cubemap probe (v3) at exposure=$EV ==="
  GZ_SIM_RESOURCE_PATH="$UPG_MODELS" \
  GZ_FILAMENT_QUALITY_PRESET=medium \
  GZ_FILAMENT_TONEMAPPER=linear \
  GZ_FILAMENT_BLOOM=0 \
  GZ_FILAMENT_EXPOSURE="$EV" \
  GZ_FILAMENT_SENSOR_TONEMAP=1 \
  /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 2 --iterations 60 --render-engine-server filament "$STUDY/warehouse_probe_capture.sdf" > "$STUDY/logs/probe_v3_${EV}.log" 2>&1 || true

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for fn in px nx py ny pz nz; do
    local LAST=$(ls -1 "$STUDY/tmp_probe/${fn}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    if [ -n "$LAST" ]; then
      cp "$LAST" "$OUTD/${fn}.png"
    else
      echo "  WARNING: missing face $fn at ev=$EV"
    fi
  done
  rm -rf "$STUDY/tmp_probe"
}

capture_ev 1.0  "$STUDY/probe_ev_high"
capture_ev 5.0  "$STUDY/probe_ev_mid"
capture_ev 35.0 "$STUDY/probe_ev_low"

/Users/addisuzt/ws/rotary/.pixi/envs/default/bin/python3 "$STUDY/merge_cubemap_to_hdr.py"

render_4cam() {
  local ENGINE="$1"
  local PRESET="$2"
  local TONEMAP="$3"
  local TAG="$4"
  local IBL_INT="${5:-0.80}"
  local EXP="${6:-1.0}"

  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_isaac /cam_o3de_wide /cam_demo /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.6

  local ENV_ARGS=(
    "GZ_SIM_RESOURCE_PATH=$UPG_MODELS"
    "GZ_FILAMENT_QUALITY_PRESET=$PRESET"
    "GZ_FILAMENT_SENSOR_TONEMAP=1"
    "GZ_FILAMENT_LOG_FRAMETIME=1"
    "GZ_FILAMENT_IBL_HDR=$STUDY/warehouse_probe.hdr"
    "GZ_FILAMENT_IBL_INTENSITY=$IBL_INT"
    "GZ_FILAMENT_EXPOSURE=$EXP"
    "GZ_FILAMENT_SPOT_BULB_RADIUS=0.45"
    "GZ_FILAMENT_PENUMBRA_SCALE=1.4"
    "GZ_FILAMENT_BLOOM_STRENGTH=0.07"
  )
  if [ -n "$TONEMAP" ]; then
    ENV_ARGS+=("GZ_FILAMENT_TONEMAPPER=$TONEMAP")
  fi

  echo "=== Rendering v3 [$TAG] engine=$ENGINE preset=$PRESET tm=${TONEMAP:-default} ibl=$IBL_INT exp=$EXP ==="
  local LOG="$STUDY/logs/${TAG}.log"
  env "${ENV_ARGS[@]}" /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 3 --iterations 130 --render-engine-server "$ENGINE" "$STUDY/warehouse_photoreal.sdf" > "$LOG" 2>&1 || true

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for cam in isaac o3de_wide demo hero; do
    local LAST=$(ls -1 "$STUDY/tmp_${cam}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    [ -n "$LAST" ] && cp "$LAST" "$STUDY/renders/${cam}_${TAG}.png"
  done
  grep -E "PanicLog|Filament IBL|FilamentFrameTime|Error" "$LOG" | tail -n 10 || true
  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
}

render_4cam filament ultra gt7         v3_ultra_gt7    0.78 0.88
render_4cam filament ultra pbr_neutral v3_ultra_pbr    0.78 1.25
render_4cam filament ultra aces        v3_ultra_aces   0.78 0.88
echo "=== V3 BAKE + RENDER COMPLETE ==="
