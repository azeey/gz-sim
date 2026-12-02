#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
UPG_MODELS="$STUDY/upgraded_models"

render_all4() {
  local PRESET="$1"
  local TONEMAP="$2"
  local TAG="$3"
  local EXP="$4"

  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_isaac /cam_o3de_wide /cam_demo /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.5

  echo "=== [$TAG] preset=$PRESET tm=$TONEMAP exp=$EXP ==="
  local LOG="$STUDY/logs/${TAG}.log"
  GZ_SIM_RESOURCE_PATH="$UPG_MODELS" \
  GZ_FILAMENT_QUALITY_PRESET="$PRESET" \
  GZ_FILAMENT_TONEMAPPER="$TONEMAP" \
  GZ_FILAMENT_EXPOSURE="$EXP" \
  GZ_FILAMENT_IBL_HDR="$STUDY/warehouse_probe.hdr" \
  GZ_FILAMENT_IBL_INTENSITY=0.78 \
  GZ_FILAMENT_SPOT_BULB_RADIUS=0.45 \
  GZ_FILAMENT_PENUMBRA_SCALE=1.4 \
  GZ_FILAMENT_BLOOM_STRENGTH=0.07 \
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
  grep -E "PanicLog|FilamentFrameTime" "$LOG" | tail -n 8 || true
  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
}

render_all4 medium aces        v5_upgraded_medium     0.98
render_all4 high   aces        v5_upgraded_high       0.98
render_all4 ultra  aces        v5_upgraded_ultra_aces 0.98
render_all4 ultra  gt7         v5_upgraded_ultra_gt7  0.92
render_all4 ultra  pbr_neutral v5_upgraded_ultra_pbr  1.32
render_all4 ultra  agx_punchy  v5_upgraded_ultra_agx  0.95
echo "=== V5 FLOOR-FIXED SUITE COMPLETE ==="
