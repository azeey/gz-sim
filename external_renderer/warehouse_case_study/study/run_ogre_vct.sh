#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
ORIG_MODELS=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/gazebo_simple_warehouse/models
UPG_MODELS="$STUDY/upgraded_models"

run_ogre_vct() {
  local TAG="$1"
  local WORLD="$2"
  local RES="$3"

  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
  local PIDS=()
  for t in /cam_isaac /cam_o3de_wide /cam_demo /cam_hero; do
    /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t "$t" >/dev/null 2>&1 &
    PIDS+=($!)
  done
  sleep 0.5

  echo "=== Rendering Ogre2 VCT [$TAG] ==="
  local T0=$(date +%s.%N)
  local LOG="$STUDY/logs/${TAG}.log"
  GZ_SIM_RESOURCE_PATH="$RES" \
  /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
    gz sim -s -r -v 3 --iterations 130 --render-engine-server ogre2 "$WORLD" > "$LOG" 2>&1 || true
  local T1=$(date +%s.%N)

  for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done
  wait 2>/dev/null || true

  for cam in isaac o3de_wide demo hero; do
    local LAST=$(ls -1 "$STUDY/tmp_${cam}"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
    [ -n "$LAST" ] && cp "$LAST" "$STUDY/renders/${cam}_${TAG}.png"
  done
  echo "  Elapsed: $(echo "$T1 - $T0" | bc 2>/dev/null || echo "done") s"
  grep -iE "vct|global|err|warn|metal|voxel|gi" "$LOG" | tail -n 15 || true
  rm -rf "$STUDY/tmp_isaac" "$STUDY/tmp_o3de_wide" "$STUDY/tmp_demo" "$STUDY/tmp_hero"
}

run_ogre_vct v5_baseline_ogre2_vct32 "$STUDY/warehouse_baseline_vct32.sdf" "$ORIG_MODELS"
run_ogre_vct v5_baseline_ogre2_vct64 "$STUDY/warehouse_baseline_vct64.sdf" "$ORIG_MODELS"
run_ogre_vct v5_upgraded_ogre2_vct64 "$STUDY/warehouse_photoreal_vct64.sdf" "$UPG_MODELS"
echo "=== OGRE2 VCT SUITE COMPLETE ==="
