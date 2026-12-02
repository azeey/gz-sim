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

  echo "=== Capturing physical-1/d2 warehouse cubemap probe at exposure=$EV ==="
  GZ_SIM_RESOURCE_PATH="$UPG_MODELS" \
  GZ_FILAMENT_QUALITY_PRESET=medium \
  GZ_FILAMENT_TONEMAPPER=linear \
  GZ_FILAMENT_BLOOM=0 \
  GZ_FILAMENT_EXPOSURE="$EV" \
  GZ_FILAMENT_SENSOR_TONEMAP=1 \
  /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 2 --iterations 60 --render-engine-server filament "$STUDY/warehouse_probe_capture.sdf" > "$STUDY/logs/probe_phys_${EV}.log" 2>&1 || true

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

if [ "${BAKE:-1}" = "1" ]; then
  capture_ev 1.0  "$STUDY/probe_ev_high"
  capture_ev 5.0  "$STUDY/probe_ev_mid"
  capture_ev 35.0 "$STUDY/probe_ev_low"
  /Users/addisuzt/ws/rotary/.pixi/envs/default/bin/python3 "$STUDY/merge_cubemap_to_hdr.py"
fi

render_4cam() {
  local PRESET="$1"
  local TONEMAP="$2"
  local TAG="$3"
  local IBL_INT="${4:-0.42}"
  local EXP="${5:-1.05}"
  local CONTRAST="${6:-1.00}"
  local SAT="${7:-1.00}"

  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_isaac /cam_o3de_wide /cam_demo /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.5

  echo "=== [$TAG] preset=$PRESET tm=$TONEMAP ibl=$IBL_INT exp=$EXP c=$CONTRAST sat=$SAT ==="
  local LOG="$STUDY/logs/${TAG}.log"
  GZ_SIM_RESOURCE_PATH="$UPG_MODELS" \
  GZ_FILAMENT_QUALITY_PRESET="$PRESET" \
  GZ_FILAMENT_TONEMAPPER="$TONEMAP" \
  GZ_FILAMENT_EXPOSURE="$EXP" \
  GZ_FILAMENT_CONTRAST="$CONTRAST" \
  GZ_FILAMENT_SATURATION="$SAT" \
  GZ_FILAMENT_IBL_HDR="$STUDY/warehouse_probe.hdr" \
  GZ_FILAMENT_IBL_INTENSITY="$IBL_INT" \
  GZ_FILAMENT_SPOT_BULB_RADIUS=0.45 \
  GZ_FILAMENT_PENUMBRA_SCALE=1.4 \
  GZ_FILAMENT_BLOOM_STRENGTH=0.06 \
  GZ_FILAMENT_SSR=0 \
  GZ_FILAMENT_SENSOR_TONEMAP=1 \
  GZ_FILAMENT_LOG_FRAMETIME=1 \
  /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 3 --iterations 130 --render-engine-server filament "$STUDY/warehouse_photoreal.sdf" > "$LOG" 2>&1 || true

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for cam in isaac o3de_wide demo hero; do
    local LAST=$(ls -1 "$STUDY/tmp_${cam}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    [ -n "$LAST" ] && cp "$LAST" "$STUDY/renders/${cam}_${TAG}.png"
  done
  grep -E "PanicLog|FilamentFrameTime|Error" "$LOG" | tail -n 8 || true
  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
}

render_4cam medium aces       v8_phys_medium_aces 0.25 0.96 1.05 1.08
render_4cam high   aces       v8_phys_high_aces   0.25 0.96 1.05 1.08
render_4cam ultra  aces       v8_phys_ultra_aces  0.25 0.96 1.05 1.08
render_4cam ultra  gt7        v8_phys_ultra_gt7   0.26 0.78 1.02 1.04
render_4cam ultra  agx_punchy v8_phys_ultra_agx   0.26 0.76 1.00 1.02
echo "=== V8 FINAL PHYSICAL-LIGHT SUITE COMPLETE ==="
