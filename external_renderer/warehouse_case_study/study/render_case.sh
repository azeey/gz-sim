#!/usr/bin/env zsh
set -u
export GZ_IP=127.0.0.1
STUDY=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study
ORIG_MODELS=/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/gazebo_simple_warehouse/models
mkdir -p "$STUDY/renders" "$STUDY/logs"

ENGINE="${1:-filament}"
PRESET="${2:-ultra}"
TAG="${3:-baseline_filament}"
WORLD="${4:-$STUDY/warehouse_baseline.sdf}"
RESPATH="${5:-$ORIG_MODELS}"
IBL="${6:-}"
IBL_INT="${7:-0.7}"

rm -rf "$STUDY/tmp_demo" "$STUDY/tmp_hero"
/opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t /cam_demo >/dev/null 2>&1 &
P1=$!
/opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml gz topic -e -n 10 -t /cam_hero >/dev/null 2>&1 &
P2=$!
sleep 0.5

ENV_ARGS=(
  "GZ_SIM_RESOURCE_PATH=$RESPATH"
  "GZ_FILAMENT_QUALITY_PRESET=$PRESET"
  "GZ_FILAMENT_SENSOR_TONEMAP=1"
  "GZ_FILAMENT_LOG_FRAMETIME=1"
)
if [ -n "$IBL" ]; then
  ENV_ARGS+=(
    "GZ_FILAMENT_IBL_HDR=$IBL"
    "GZ_FILAMENT_IBL_INTENSITY=$IBL_INT"
  )
fi
if [ -n "${EXTRA_ENV:-}" ]; then
  for kv in ${(z)EXTRA_ENV}; do
    ENV_ARGS+=("$kv")
  done
fi

echo "=== [$TAG] engine=$ENGINE preset=$PRESET ==="
LOG="$STUDY/logs/${TAG}.log"
env "${ENV_ARGS[@]}" /opt/homebrew/bin/pixi run --manifest-path /Users/addisuzt/ws/rotary/pixi.toml \
  gz sim -s -r -v 3 --iterations 130 --render-engine-server "$ENGINE" "$WORLD" > "$LOG" 2>&1 || true

kill $P1 $P2 2>/dev/null || true
wait $P1 $P2 2>/dev/null || true

LAST_D=$(ls -1 "$STUDY/tmp_demo"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
LAST_H=$(ls -1 "$STUDY/tmp_hero"/*.png 2>/dev/null | sort -V | tail -n 1 || true)
[ -n "$LAST_D" ] && cp "$LAST_D" "$STUDY/renders/demo_${TAG}.png"
[ -n "$LAST_H" ] && cp "$LAST_H" "$STUDY/renders/hero_${TAG}.png"
grep -E "PanicLog|Filament quality|Filament IBL|FilamentFrameTime" "$LOG" | tail -n 14 || true
echo "  Saved: demo_${TAG}.png=$([ -n "$LAST_D" ] && basename "$LAST_D" || echo MISSING) hero_${TAG}.png=$([ -n "$LAST_H" ] && basename "$LAST_H" || echo MISSING)"
rm -rf "$STUDY/tmp_demo" "$STUDY/tmp_hero"
