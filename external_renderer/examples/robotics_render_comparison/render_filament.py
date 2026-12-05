#!/usr/bin/env python3
"""Render all 4 robotics comparison scenes in Filament (gz-rendering filament-gltfio worktree overlay)."""
from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
WS_ROOT = EXT_DIR.parent.parent.parent
SCENES_JSON = ROOT / "scenes" / "scenes.json"
OUT_DIR = ROOT / "renders" / "filament"
LOG_DIR = ROOT / "logs" / "filament"
UPGRADED = str(EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models")
FIL_PREFIX = os.environ.get("GZ_FILAMENT_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_filament"))


def render_one(sc: dict, preset: str, tonemapper: str, out_png: Path | None = None):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    sid = sc["id"]
    out_png = out_png or OUT_DIR / f"{sid}.png"
    if out_png.exists():
        out_png.unlink()

    # World name matches tmp_dir in generate_scenes.py
    world_name = sid.split("_", 1)[1]
    frame_dir = Path(f"/tmp/gz_cmp_frames_{world_name}")
    if frame_dir.exists():
        shutil.rmtree(frame_dir)

    env_prefix = (
        f'export PATH="{WS_ROOT}/.pixi/envs/default/bin:{WS_ROOT}/install/bin:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
        'export GZ_IP=127.0.0.1; '
        f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED}:${{GZ_SIM_RESOURCE_PATH:-}}"; '
        f'set +u; if [ -f {WS_ROOT}/install/setup.sh ]; then source {WS_ROOT}/install/setup.sh; fi; set -u; '
        f'export GZ_RENDERING_INSTALL_PREFIX="{FIL_PREFIX}"; '
        f'export GZ_RENDERING_PLUGIN_PATH="{FIL_PREFIX}/lib/gz-rendering/engine-plugins"; '
        f'export GZ_RENDERING_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering"; '
        f'export GZ_RENDERING_FILAMENT_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering/filament/media"; '
        f'export DYLD_LIBRARY_PATH="{FIL_PREFIX}/lib:${{DYLD_LIBRARY_PATH:-}}"; '
    )

    # Filament lights the scene with the same file it shows as sky, and image-based
    # lighting casts no shadows, so scenes whose HDRI contains a sun use a sun-free copy.
    fil_hdr = sc.get("filament_hdr", sc["hdr"])
    hdr_env = (
        f'export GZ_FILAMENT_SKY_HDR="{fil_hdr}"; '
        if sc["has_sky"]
        else f'export GZ_FILAMENT_IBL_HDR="{fil_hdr}"; '
    )

    fil_env = (
        f'export GZ_FILAMENT_QUALITY_PRESET="{preset}"; '
        f'export GZ_FILAMENT_TONEMAPPER="{tonemapper}"; '
        f'export GZ_FILAMENT_IBL_INTENSITY="{sc["filament_ibl_intensity"]}"; '
        f'export GZ_FILAMENT_EXPOSURE="{sc.get("filament_exposure", 1.0)}"; '
        'export GZ_FILAMENT_SENSOR_TONEMAP=1; '
        'export GZ_FILAMENT_SSR=0; '
        + hdr_env
    )

    # For warehouse interior, match run_isaac_tune.sh physical bulb radius / penumbra
    if sid == "01_warehouse_intralogistics":
        fil_env += (
            'export GZ_FILAMENT_SPOT_BULB_RADIUS=0.45; '
            'export GZ_FILAMENT_PENUMBRA_SCALE=1.4; '
            'export GZ_FILAMENT_BLOOM_STRENGTH=0.06; '
        )

    gz_ruby = f"{WS_ROOT}/.pixi/envs/default/bin/ruby {WS_ROOT}/install/bin/gz" if (WS_ROOT / ".pixi/envs/default/bin/ruby").exists() else "gz"
    sub_cmd = ["/bin/zsh", "-c", env_prefix + f'exec {gz_ruby} topic -e -n 10 -t /eval_camera >/dev/null 2>&1']
    gz_cmd = [
        "/bin/zsh", "-c",
        env_prefix + fil_env + f'exec {gz_ruby} sim -s -r -v 3 --iterations 45 --render-engine-server filament "{sc["sdf"]}"',
    ]

    log_path = LOG_DIR / f"{sid}.log"
    print(f"\n[filament] === Rendering {sid} (preset={preset}, tm={tonemapper}, ibl={sc['filament_ibl_intensity']}) ===", flush=True)
    t0 = time.monotonic()

    sub_proc = subprocess.Popen(sub_cmd, start_new_session=True)
    time.sleep(0.5)
    with log_path.open("w", encoding="utf-8") as log_f:
        gz_proc = subprocess.Popen(gz_cmd, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            gz_proc.wait(timeout=120)
        except subprocess.TimeoutExpired:
            print(f"[filament] TIMEOUT on {sid}!", flush=True)
            os.killpg(os.getpgid(gz_proc.pid), signal.SIGKILL)
        finally:
            if sub_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(sub_proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
            time.sleep(0.2)
            if sub_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(sub_proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass

    pngs = sorted(glob.glob(str(frame_dir / "*.png")))
    dt = time.monotonic() - t0
    if pngs:
        shutil.copy2(pngs[-1], out_png)
        print(f"[filament] Saved {out_png} ({out_png.stat().st_size // 1024} KB, {len(pngs)} frames) in {dt:.1f}s", flush=True)
    else:
        print(f"[filament] ERROR: no frames in {frame_dir}! Check {log_path}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None)
    ap.add_argument("--preset", default="ultra")
    ap.add_argument("--tonemapper", default="agx")
    ap.add_argument("--ibl", type=float, default=None, help="Trial: override filament_ibl_intensity")
    ap.add_argument("--exposure", type=float, default=None, help="Trial: override filament_exposure")
    ap.add_argument("--hdr", default=None, help="Trial: override the HDRI used by Filament")
    ap.add_argument("--out-suffix", default="", help="Trial: write diag/filament_<NN>_<suffix>.png")
    args = ap.parse_args()
    trial = args.ibl is not None or args.exposure is not None or args.hdr is not None
    if trial and not args.out_suffix:
        raise SystemExit("--ibl/--exposure/--hdr require --out-suffix so the comparison render is not overwritten")

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    for _s in manifest:
        for _k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
            if _s.get(_k) and not Path(_s[_k]).is_absolute():
                _s[_k] = str((ROOT / _s[_k]).resolve())
    for sc in manifest:
        if args.scene and sc["id"] != args.scene:
            continue
        out_png = None
        if args.out_suffix:
            if args.ibl is not None:
                sc["filament_ibl_intensity"] = args.ibl
            if args.exposure is not None:
                sc["filament_exposure"] = args.exposure
            if args.hdr is not None:
                sc["filament_hdr"] = args.hdr
            (ROOT / "diag").mkdir(exist_ok=True)
            out_png = ROOT / "diag" / f"filament_{sc['id'][:2]}_{args.out_suffix}.png"
        render_one(sc, preset=args.preset, tonemapper=args.tonemapper, out_png=out_png)


if __name__ == "__main__":
    main()
