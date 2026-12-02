#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
ORIG_MODELS=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/gazebo_simple_warehouse/models
UPG_MODELS="$STUDY/upgraded_models"
mkdir -p "$STUDY/logs" "$STUDY/renders"

render_all4() {
  local ENGINE="$1"
  local PRESET="$2"
  local TONEMAP="$3"
  local TAG="$4"
  local WORLD="$5"
  local RESPATH="$6"
  local USE_PROBE="$7"
  local EXP="${8:-1.0}"

  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_isaac /cam_o3de_wide /cam_demo /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.6

  local ENV_ARGS=(
    "GZ_SIM_RESOURCE_PATH=$RESPATH"
    "GZ_FILAMENT_QUALITY_PRESET=$PRESET"
    "GZ_FILAMENT_SENSOR_TONEMAP=1"
    "GZ_FILAMENT_LOG_FRAMETIME=1"
    "GZ_FILAMENT_EXPOSURE=$EXP"
  )
  if [ "$USE_PROBE" = "1" ]; then
    ENV_ARGS+=(
      "GZ_FILAMENT_IBL_HDR=$STUDY/warehouse_probe.hdr"
      "GZ_FILAMENT_IBL_INTENSITY=0.78"
      "GZ_FILAMENT_SPOT_BULB_RADIUS=0.45"
      "GZ_FILAMENT_PENUMBRA_SCALE=1.4"
      "GZ_FILAMENT_BLOOM_STRENGTH=0.07"
      "GZ_FILAMENT_SSR=0"
    )
  fi
  if [ -n "$TONEMAP" ]; then
    ENV_ARGS+=("GZ_FILAMENT_TONEMAPPER=$TONEMAP")
  fi

  echo "=== [$TAG] engine=$ENGINE preset=$PRESET tm=${TONEMAP:-default} probe=$USE_PROBE exp=$EXP ==="
  local LOG="$STUDY/logs/${TAG}.log"
  env "${ENV_ARGS[@]}" /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 3 --iterations 130 --render-engine-server "$ENGINE" "$WORLD" > "$LOG" 2>&1 || true

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for cam in isaac o3de_wide demo hero; do
    local LAST=$(ls -1 "$STUDY/tmp_${cam}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    [ -n "$LAST" ] && cp "$LAST" "$STUDY/renders/${cam}_${TAG}.png"
  done
  grep -E "PanicLog|FilamentFrameTime" "$LOG" | tail -n 8 || true
  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
}

# 1. Baseline unmodified Gazebo assets (Ogre2 & Filament Ultra) at exact matched cameras
render_all4 ogre2    parity ""          v4_baseline_ogre2     "$STUDY/warehouse_baseline.sdf" "$ORIG_MODELS" 0 1.0
render_all4 filament ultra  aces        v4_baseline_filament  "$STUDY/warehouse_baseline.sdf" "$ORIG_MODELS" 0 1.0

# 2. Upgraded USD-faithful assets + 16-lamp area-regularized rig + baked warehouse HDRI probe
render_all4 ogre2    parity ""          v4_upgraded_ogre2     "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 0 1.0
render_all4 filament medium aces        v4_upgraded_medium    "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 0.98
render_all4 filament high   aces        v4_upgraded_high      "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 0.98
render_all4 filament ultra  aces        v4_upgraded_ultra_aces "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 0.98
render_all4 filament ultra  gt7         v4_upgraded_ultra_gt7  "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 0.92
render_all4 filament ultra  pbr_neutral v4_upgraded_ultra_pbr  "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 1.32
render_all4 filament ultra  agx_punchy  v4_upgraded_ultra_agx  "$STUDY/warehouse_photoreal.sdf" "$UPG_MODELS" 1 0.95

echo "=== V4 FINAL SUITE COMPLETE ==="
