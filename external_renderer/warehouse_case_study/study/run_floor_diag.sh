#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
DIAG="$STUDY/floor_diag"

run_case() {
  local TAG="$1"
  local RES="$2"
  local SSR="$3"
  rm -rf "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_isaac" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_o3de_wide /cam_demo /cam_isaac /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 8 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.5
  echo "=== Rendering floor test [$TAG] SSR=$SSR ==="
  GZ_SIM_RESOURCE_PATH="$RES" \
  GZ_FILAMENT_QUALITY_PRESET=ultra \
  GZ_FILAMENT_TONEMAPPER=aces \
  GZ_FILAMENT_EXPOSURE=0.98 \
  GZ_FILAMENT_IBL_HDR="$STUDY/warehouse_probe.hdr" \
  GZ_FILAMENT_IBL_INTENSITY=0.78 \
  GZ_FILAMENT_SPOT_BULB_RADIUS=0.45 \
  GZ_FILAMENT_PENUMBRA_SCALE=1.4 \
  GZ_FILAMENT_BLOOM_STRENGTH=0.07 \
  GZ_FILAMENT_SSR="$SSR" \
  GZ_FILAMENT_SENSOR_TONEMAP=1 \
  /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 2 --iterations 110 --render-engine-server filament "$STUDY/warehouse_photoreal.sdf" > "$DIAG/${TAG}.log" 2>&1 || true

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for cam in o3de_wide demo isaac hero; do
    local LAST=$(ls -1 "$STUDY/tmp_${cam}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    [ -n "$LAST" ] && cp "$LAST" "$DIAG/${cam}_${TAG}.png"
  done
  rm -rf "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_isaac" "$STUDY/tmp_hero"
}

run_case v4_ssr0 "$STUDY/upgraded_models" 0
run_case A_ssr1  "$DIAG/models_A"         1
run_case A_ssr0  "$DIAG/models_A"         0
run_case B_ssr1  "$DIAG/models_B"         1
run_case B_ssr0  "$DIAG/models_B"         0
echo "=== FLOOR DIAGNOSTIC RENDERS DONE ==="
